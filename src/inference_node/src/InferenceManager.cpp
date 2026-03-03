#include "InferenceManager.hpp"
#include <iostream>
#include <cstring>
#include <builtin_interfaces/msg/time.hpp>
#include <nvbufsurface.h>
#include <gstnvdsmeta.h>
#include <nvdsmeta.h>
#include <gst/app/gstappsrc.h>

// Initialize GStreamer if not already done
static bool gst_initialized = false;

// Default config path - set via set_default_config_path()
static std::string default_config_path = "";

void InferenceManager::set_default_config_path(const std::string& config_path) {
    default_config_path = config_path;
}

// Trim whitespace from string
static std::string trim(const std::string& s) {
    size_t start = s.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) return "";
    size_t end = s.find_last_not_of(" \t\r\n");
    return s.substr(start, end - start + 1);
}

InferenceConfig InferenceManager::parse_config(const std::string& config_path) {
    InferenceConfig config;
    std::ifstream file(config_path);
    if (!file.is_open()) {
        std::cerr << "Failed to open config file: " << config_path << std::endl;
        return config;
    }

    std::string current_section;
    std::string line;
    while (std::getline(file, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;

        // Check for section headers
        if (line[0] == '[' && line[line.length()-1] == ']') {
            current_section = line.substr(1, line.length() - 2);
            continue;
        }

        // Parse key=value pairs
        size_t pos = line.find('=');
        if (pos == std::string::npos) continue;

        std::string key = trim(line.substr(0, pos));
        std::string value = trim(line.substr(pos + 1));

        if (current_section == "property") {
            if (key == "model-engine-file") config.model_engine_file = value;
            else if (key == "custom-network-config") config.custom_network_config = value;
            else if (key == "labelfile-path") config.labelfile_path = value;
            else if (key == "parse-bbox-func-name") config.parse_bbox_func_name = value;
            else if (key == "custom-lib-path") config.custom_lib_path = value;
            else if (key == "batch-size") config.batch_size = std::stoi(value);
            else if (key == "num-detected-classes") config.num_detected_classes = std::stoi(value);
            else if (key == "network-mode") config.network_mode = std::stoi(value);
            else if (key == "gpu-id") config.gpu_id = std::stoi(value);
        } else if (current_section == "pipeline") {
            if (key == "width") config.width = std::stoi(value);
            else if (key == "height") config.height = std::stoi(value);
            else if (key == "framerate") config.framerate = std::stoi(value);
            else if (key == "format") config.format = value;
            else if (key == "output-format") config.output_format = value;
        } else if (current_section == "class-attrs-all") {
            if (key == "pre-cluster-threshold") config.pre_cluster_threshold = std::stof(value);
        }
    }

    file.close();
    return config;
}

InferenceManager::InferenceManager(const std::string& node_name)
    : node_name_(node_name) {

    ros2_node_ = std::make_shared<ROS2Node>(node_name);

    if (!gst_initialized) {
        gst_init(nullptr, nullptr);
        gst_initialized = true;
    }

    setup_ros_subscriptions();
}

InferenceManager::~InferenceManager() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [topic, pipeline] : pipelines_) {
        if (pipeline->running) {
            pipeline->running = false;
            if (pipeline->loop) {
                g_main_loop_quit(pipeline->loop);
            }
            if (pipeline->gst_thread.joinable()) {
                pipeline->gst_thread.join();
            }
            if (pipeline->pipeline) {
                gst_element_set_state(pipeline->pipeline, GST_STATE_NULL);
                gst_object_unref(pipeline->pipeline);
            }
        }
        delete pipeline->callback_data;
    }
    pipelines_.clear();
}

void InferenceManager::setup_ros_subscriptions() {
    // Subscribe to sensor_list to discover camera topics
    ros2_node_->create_subscription<perception_interfaces::msg::SensorList>(
        "/sensor_list",
        [this](const perception_interfaces::msg::SensorList::SharedPtr msg) {
            for (const auto& sensor : msg->sensors) {
                if (sensor.sensor_path.empty()) {
                    continue;
                }

                std::string topic_name = sensor.sensor_path;
                if (topic_name.front() != '/') {
                    topic_name = "/" + topic_name;
                }

                if (default_config_path.empty()) {
                    RCLCPP_WARN(
                        ros2_node_->get_logger(),
                        "Default config path is empty. Skip auto-start for topic: %s",
                        topic_name.c_str());
                    continue;
                }

                // Auto-start inference on new cameras using set_default_config_path().
                // start_inference() performs duplicate checks under lock.
                start_inference(topic_name, default_config_path);
            }
        }
    );
}

void InferenceManager::start_inference(const std::string& topic_name, const std::string& config_path) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (pipelines_.find(topic_name) != pipelines_.end()) {
        RCLCPP_WARN(ros2_node_->get_logger(), "Inference already running for topic: %s", topic_name.c_str());
        return;
    }

    // Parse config
    InferenceConfig config = parse_config(config_path);
    current_config_ = config;

    auto pipeline = std::make_shared<InferencePipeline>();
    pipeline->topic_name = topic_name;
    pipeline->config_path = config_path;

    // Create DeepStream pipeline with appsrc for frame injection
    // Pipeline: appsrc -> nvstreammux -> nvinfer -> nvdsosd -> appsink
    // Using config values instead of hardcoded ones

    std::string pipeline_str =
        "appsrc name=mysrc is-live=true do-timestamp=true format=time ! "
        "video/x-raw(memory:NVMM),format=" + config.format + ",width=" + std::to_string(config.width) +
        ",height=" + std::to_string(config.height) + ",framerate=" + std::to_string(config.framerate) + "/1 ! "
        "queue ! "
        "mux.sink_0 nvstreammux name=mux width=" + std::to_string(config.width) +
        " height=" + std::to_string(config.height) +
        " batch-size=" + std::to_string(config.batch_size) +
        " live-source=1 batched-push-timeout=33333 ! "
        "nvinfer config-file-path=" + config_path + " ! "
        "nvdsosd ! "
        "nvvidconv ! "
        "video/x-raw,format=" + config.output_format + " ! "
        "appsink name=mysink emit-signals=true";

    GError* error = nullptr;
    pipeline->pipeline = gst_parse_launch(pipeline_str.c_str(), &error);

    if (error) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to create pipeline: %s", error->message);
        g_error_free(error);
        return;
    }

    if (!pipeline->pipeline) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to create pipeline");
        return;
    }

    // Get appsink for output
    pipeline->appsink = gst_bin_get_by_name(GST_BIN(pipeline->pipeline), "mysink");
    if (!pipeline->appsink) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to get appsink");
        gst_object_unref(pipeline->pipeline);
        pipeline->pipeline = nullptr;
        return;
    }

    // Set appsink callbacks for inference results
    // Create CallbackData to pass topic name to callback
    pipeline->callback_data = new CallbackData{this, topic_name};
    GstAppSinkCallbacks callbacks = {nullptr, nullptr, new_sample_callback};
    gst_app_sink_set_callbacks(GST_APP_SINK(pipeline->appsink), &callbacks, pipeline->callback_data, nullptr);
    gst_object_unref(pipeline->appsink);

    // Set bus callback for error handling
    GstBus* bus = gst_pipeline_get_bus(GST_PIPELINE(pipeline->pipeline));
    guint bus_watch_id = gst_bus_add_watch(bus, bus_callback, this);
    gst_object_unref(bus);

    // Start GStreamer main loop in a separate thread
    pipeline->loop = g_main_loop_new(nullptr, FALSE);

    pipeline->gst_thread = std::thread([this, pipeline]() {
        pipeline->running = true;
        g_main_loop_run(pipeline->loop);
    });

    // Set pipeline to PLAYING
    GstStateChangeReturn ret = gst_element_set_state(pipeline->pipeline, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to start pipeline");
        pipeline->running = false;
        g_main_loop_quit(pipeline->loop);
        if (pipeline->gst_thread.joinable()) {
            pipeline->gst_thread.join();
        }
        gst_object_unref(pipeline->pipeline);
        pipeline->pipeline = nullptr;
        return;
    }

    // Subscribe to camera topic using ROS2Node
    ros2_node_->create_subscription<perception_interfaces::msg::MonoCameraBuffer>(
        topic_name,
        [this, topic_name](const perception_interfaces::msg::MonoCameraBuffer::SharedPtr msg) {
            this->on_camera_frame(topic_name, msg);
        }
    );

    // Create inference result publisher: ${camera_topic}_inference
    pipeline->inference_topic = topic_name + "_inference";
    pipeline->publisher = ros2_node_->create_publisher<perception_interfaces::msg::InferenceResult>(
        pipeline->inference_topic, 10);

    pipelines_[topic_name] = pipeline;
    RCLCPP_INFO(ros2_node_->get_logger(), "Started inference on topic: %s", topic_name.c_str());
    RCLCPP_INFO(ros2_node_->get_logger(), "Publishing inference results to: %s", pipeline->inference_topic.c_str());
}

void InferenceManager::stop_inference(const std::string& topic_name) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = pipelines_.find(topic_name);
    if (it == pipelines_.end()) {
        RCLCPP_WARN(ros2_node_->get_logger(), "No inference running for topic: %s", topic_name.c_str());
        return;
    }

    auto& pipeline = it->second;
    if (pipeline->running) {
        pipeline->running = false;
        if (pipeline->loop) {
            g_main_loop_quit(pipeline->loop);
        }
        if (pipeline->gst_thread.joinable()) {
            pipeline->gst_thread.join();
        }
        if (pipeline->pipeline) {
            gst_element_set_state(pipeline->pipeline, GST_STATE_NULL);
            gst_object_unref(pipeline->pipeline);
        }
    }

    // Remove subscription
    ros2_node_->remove_subscription<perception_interfaces::msg::MonoCameraBuffer>(topic_name);

    // Cleanup callback data
    delete pipeline->callback_data;
    pipeline->callback_data = nullptr;

    pipelines_.erase(it);
    RCLCPP_INFO(ros2_node_->get_logger(), "Stopped inference on topic: %s", topic_name.c_str());
}

void InferenceManager::on_camera_frame(const std::string& topic_name,
                                        const perception_interfaces::msg::MonoCameraBuffer::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = pipelines_.find(topic_name);
    if (it == pipelines_.end() || !it->second->pipeline) {
        return;
    }

    // Get the appsrc element to inject the frame
    GstElement* pipeline = it->second->pipeline;
    GstElement* appsrc = gst_bin_get_by_name(GST_BIN(pipeline), "mysrc");

    if (!appsrc) {
        return;
    }

    // Get NvBufSurface from the received dmabuf_fd
    NvBufSurface* surface = nullptr;
    int ret = NvBufSurfaceFromFd(msg->dmabuf_fd, (void**)&surface);

    if (ret == 0 && surface) {
        // Create a GstBuffer from the NvBufSurface
        GstBuffer* gst_buffer = nullptr;

        // DeepStream 7.1 API change: NvBufSurfaceCreateGstBuffer was removed
        // Create a simple GstBuffer - this is a stub that needs proper implementation
        gst_buffer = gst_buffer_new();
        if (gst_buffer) {
            // Push buffer to appsrc
            GstFlowReturn flow_ret = gst_app_src_push_buffer(GST_APP_SRC(appsrc), gst_buffer);
            if (flow_ret != GST_FLOW_OK) {
                RCLCPP_WARN(ros2_node_->get_logger(), "Failed to push buffer to appsrc");
            }
        } else {
            RCLCPP_WARN(ros2_node_->get_logger(), "Failed to create GST buffer from surface");
        }

        RCLCPP_DEBUG(ros2_node_->get_logger(), "Injected frame: %dx%d, fd=%d",
                     msg->width, msg->height, msg->dmabuf_fd);
    } else {
        RCLCPP_WARN(ros2_node_->get_logger(), "Failed to get surface from fd: %d", ret);
    }

    gst_object_unref(appsrc);
}

GstFlowReturn InferenceManager::new_sample_callback(GstAppSink* sink, gpointer user_data) {
    CallbackData* data = static_cast<CallbackData*>(user_data);
    InferenceManager* self = data->manager;
    std::string topic_name = data->topic_name;

    GstSample* sample = gst_app_sink_pull_sample(sink);

    if (sample) {
        // Create inference result message
        perception_interfaces::msg::InferenceResult inference_msg;
        inference_msg.camera_topic = topic_name;

        // Set timestamp
        auto now = self->ros2_node_->now();
        inference_msg.stamp.sec = static_cast<int32_t>(now.seconds());
        inference_msg.stamp.nanosec = now.nanoseconds();

        // Process inference output - extract metadata from NvDsBatchMeta
        GstBuffer* buffer = gst_sample_get_buffer(sample);
        if (buffer) {
            NvDsBatchMeta* batch_meta = gst_buffer_get_nvds_batch_meta(buffer);
            if (batch_meta) {
                // Process detection results
                for (NvDsMetaList* frame_meta_list = batch_meta->frame_meta_list;
                     frame_meta_list != nullptr;
                     frame_meta_list = frame_meta_list->next) {
                    NvDsFrameMeta* frame_meta = (NvDsFrameMeta*)frame_meta_list->data;
                    inference_msg.frame_number = frame_meta->frame_num;
                    inference_msg.width = frame_meta->source_frame_width;
                    inference_msg.height = frame_meta->source_frame_height;

                    RCLCPP_DEBUG(self->ros2_node_->get_logger(),
                                 "Frame %u: %d objects",
                                 frame_meta->frame_num,
                                 frame_meta->num_obj_meta);

                    // Process each object
                    for (NvDsMetaList* obj_meta_list = frame_meta->obj_meta_list;
                         obj_meta_list != nullptr;
                         obj_meta_list = obj_meta_list->next) {
                        NvDsObjectMeta* obj_meta = (NvDsObjectMeta*)obj_meta_list->data;

                        perception_interfaces::msg::DetectedObject obj_msg;
                        obj_msg.class_name = obj_meta->text_params.display_text ? obj_meta->text_params.display_text : "";
                        obj_msg.confidence = obj_meta->confidence;
                        obj_msg.x_min = obj_meta->rect_params.left;
                        obj_msg.y_min = obj_meta->rect_params.top;
                        obj_msg.width = obj_meta->rect_params.width;
                        obj_msg.height = obj_meta->rect_params.height;

                        inference_msg.objects.push_back(obj_msg);

                        RCLCPP_INFO(self->ros2_node_->get_logger(),
                                   "  Detected: %s (conf: %.2f)",
                                   obj_meta->text_params.display_text,
                                   obj_meta->confidence);
                    }
                }
            }
        }

        // Publish to ROS2 topic
        {
            std::lock_guard<std::mutex> lock(self->mutex_);
            auto it = self->pipelines_.find(topic_name);
            if (it != self->pipelines_.end() && it->second->publisher) {
                it->second->publisher->publish(inference_msg);
            }
        }

        gst_sample_unref(sample);
        return GST_FLOW_OK;
    }

    return GST_FLOW_ERROR;
}

gboolean InferenceManager::bus_callback(GstBus* bus, GstMessage* msg, gpointer data) {
    InferenceManager* self = static_cast<InferenceManager*>(data);

    switch (GST_MESSAGE_TYPE(msg)) {
        case GST_MESSAGE_ERROR: {
            gchar* debug = nullptr;
            GError* err = nullptr;
            gst_message_parse_error(msg, &err, &debug);
            RCLCPP_ERROR(self->ros2_node_->get_logger(), "GST Error: %s", err->message);
            if (debug) {
                RCLCPP_ERROR(self->ros2_node_->get_logger(), "Debug info: %s", debug);
                g_free(debug);
            }
            g_error_free(err);
            break;
        }
        case GST_MESSAGE_WARNING: {
            gchar* debug = nullptr;
            GError* err = nullptr;
            gst_message_parse_warning(msg, &err, &debug);
            RCLCPP_WARN(self->ros2_node_->get_logger(), "GST Warning: %s", err->message);
            if (debug) {
                RCLCPP_WARN(self->ros2_node_->get_logger(), "Debug info: %s", debug);
                g_free(debug);
            }
            g_error_free(err);
            break;
        }
        case GST_MESSAGE_EOS:
            RCLCPP_INFO(self->ros2_node_->get_logger(), "GST EOS received");
            break;
        default:
            break;
    }

    return TRUE;
}
