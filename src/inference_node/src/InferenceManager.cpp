#include "InferenceManager.hpp"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iostream>
#include <unistd.h>

#include <builtin_interfaces/msg/time.hpp>
#include <gst/app/gstappsrc.h>
#include <gstnvdsmeta.h>
#include <nvdsmeta.h>

static bool gst_initialized = false;
static std::string default_config_path = "";

void InferenceManager::set_default_config_path(const std::string& config_path) {
    default_config_path = config_path;
}

static std::string trim(const std::string& s) {
    size_t start = s.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) return "";
    size_t end = s.find_last_not_of(" \t\r\n");
    return s.substr(start, end - start + 1);
}

static bool parse_bool(const std::string& value) {
    const std::string normalized = trim(value);
    return normalized == "1" || normalized == "true" || normalized == "TRUE" ||
           normalized == "yes" || normalized == "on";
}

static GstElement* make_element(const char* factory_name, const char* element_name) {
    GstElement* element = gst_element_factory_make(factory_name, element_name);
    if (!element) {
        std::cerr << "Failed to create GStreamer element: " << factory_name << std::endl;
    }
    return element;
}

struct StageProbeData {
    InferenceManager* manager;
    std::string stage_name;
};

static GstPadProbeReturn stage_probe_callback(
    GstPad* pad,
    GstPadProbeInfo* info,
    gpointer user_data) {
    StageProbeData* data = static_cast<StageProbeData*>(user_data);
    if (!data || !(info->type & GST_PAD_PROBE_TYPE_BUFFER)) {
        return GST_PAD_PROBE_OK;
    }

    GstBuffer* buffer = gst_pad_probe_info_get_buffer(info);
    if (!buffer) {
        return GST_PAD_PROBE_OK;
    }

    const guint64 pts_ns = GST_BUFFER_PTS_IS_VALID(buffer) ? GST_BUFFER_PTS(buffer) : GST_CLOCK_TIME_NONE;
    const guint64 dts_ns = GST_BUFFER_DTS_IS_VALID(buffer) ? GST_BUFFER_DTS(buffer) : GST_CLOCK_TIME_NONE;

    RCLCPP_INFO(
        data->manager->get_node()->get_logger(),
        "[pipeline] stage=%s pad=%s buffersize=%zu pts_ns=%" G_GUINT64_FORMAT " dts_ns=%" G_GUINT64_FORMAT,
        data->stage_name.c_str(),
        GST_PAD_NAME(pad),
        gst_buffer_get_size(buffer),
        pts_ns,
        dts_ns);

    return GST_PAD_PROBE_OK;
}

static bool add_stage_probe(
    InferenceManager* manager,
    GstElement* element,
    const char* pad_name,
    const std::string& stage_name) {
    GstPad* pad = gst_element_get_static_pad(element, pad_name);
    if (!pad) {
        RCLCPP_WARN(
            manager->get_node()->get_logger(),
            "Failed to get pad '%s' for stage '%s'",
            pad_name,
            stage_name.c_str());
        return false;
    }

    StageProbeData* probe_data = new StageProbeData{manager, stage_name};
    gst_pad_add_probe(
        pad,
        GST_PAD_PROBE_TYPE_BUFFER,
        stage_probe_callback,
        probe_data,
        [](gpointer data) {
            delete static_cast<StageProbeData*>(data);
        });
    gst_object_unref(pad);
    return true;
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

        if (line[0] == '[' && line[line.length() - 1] == ']') {
            current_section = line.substr(1, line.length() - 2);
            continue;
        }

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
            else if (key == "debug-pipeline") config.debug_pipeline = parse_bool(value);
        } else if (current_section == "class-attrs-all") {
            if (key == "pre-cluster-threshold") config.pre_cluster_threshold = std::stof(value);
        }
    }

    return config;
}

InferenceManager::InferenceManager(const std::string& node_name)
    : node_name_(node_name) {
    ros2_node_ = std::make_shared<ROS2Node>(node_name);

    if (!gst_initialized) {
        gst_init(nullptr, nullptr);
        gst_initialized = true;
    }

    dmabuf_allocator_ = gst_dmabuf_allocator_new();
    setup_ros_subscriptions();
}

InferenceManager::~InferenceManager() {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [topic, pipeline] : pipelines_) {
        if (pipeline->running.load()) {
            pipeline->running = false;
            if (pipeline->fd_receiver) {
                pipeline->fd_receiver->stop();
            }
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

    if (dmabuf_allocator_) {
        gst_object_unref(dmabuf_allocator_);
        dmabuf_allocator_ = nullptr;
    }
}

void InferenceManager::setup_ros_subscriptions() {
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

                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (pipelines_.find(topic_name) != pipelines_.end()) {
                        continue;
                    }
                }

                start_inference(topic_name, default_config_path);
            }
        });
}

void InferenceManager::start_inference(const std::string& topic_name, const std::string& config_path) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (pipelines_.find(topic_name) != pipelines_.end()) {
        return;
    }

    InferenceConfig config = parse_config(config_path);
    current_config_ = config;

    auto pipeline = std::make_shared<InferencePipeline>();
    pipeline->topic_name = topic_name;
    pipeline->config_path = config_path;
    pipeline->pipeline = create_pipeline(config, config_path);

    if (!pipeline->pipeline) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to create pipeline");
        return;
    }

    pipeline->appsink = gst_bin_get_by_name(GST_BIN(pipeline->pipeline), "mysink");
    if (!pipeline->appsink) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to get appsink");
        gst_object_unref(pipeline->pipeline);
        pipeline->pipeline = nullptr;
        return;
    }

    pipeline->callback_data = new CallbackData{this, topic_name};
    GstAppSinkCallbacks callbacks = {nullptr, nullptr, new_sample_callback};
    gst_app_sink_set_callbacks(GST_APP_SINK(pipeline->appsink), &callbacks, pipeline->callback_data, nullptr);
    gst_object_unref(pipeline->appsink);

    GstBus* bus = gst_pipeline_get_bus(GST_PIPELINE(pipeline->pipeline));
    const guint bus_watch_id = gst_bus_add_watch(bus, bus_callback, this);
    (void)bus_watch_id;
    gst_object_unref(bus);

    pipeline->loop = g_main_loop_new(nullptr, FALSE);
    pipeline->running = true;
    pipeline->gst_thread = std::thread([pipeline]() {
        g_main_loop_run(pipeline->loop);
    });

    GstStateChangeReturn ret = gst_element_set_state(pipeline->pipeline, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to start pipeline");
        pipeline->running = false;
        g_main_loop_quit(pipeline->loop);
        if (pipeline->gst_thread.joinable()) {
            pipeline->gst_thread.join();
        }
        gst_element_set_state(pipeline->pipeline, GST_STATE_NULL);
        gst_object_unref(pipeline->pipeline);
        pipeline->pipeline = nullptr;
        return;
    }

    pipeline->inference_topic = topic_name + "_inference";
    pipeline->publisher = ros2_node_->create_publisher<perception_interfaces::msg::InferenceResult>(
        pipeline->inference_topic, 10);

    pipeline->fd_receiver = std::make_unique<ipc::FdReceiver>(
        topic_name,
        [this, weak_pipeline = std::weak_ptr<InferencePipeline>(pipeline)](const ipc::FdFramePacket& packet, int dmabuf_fd) {
            if (auto locked_pipeline = weak_pipeline.lock()) {
                on_camera_frame(locked_pipeline, packet, dmabuf_fd);
            } else {
                close(dmabuf_fd);
            }
        },
        ros2_node_->get_logger());
    pipeline->fd_receiver->start();

    pipelines_[topic_name] = pipeline;
    RCLCPP_INFO(ros2_node_->get_logger(), "Started inference on topic: %s", topic_name.c_str());
    RCLCPP_INFO(ros2_node_->get_logger(), "Publishing inference results to: %s", pipeline->inference_topic.c_str());
}

GstElement* InferenceManager::create_pipeline(const InferenceConfig& config, const std::string& config_path) {
    GstElement* pipeline = gst_pipeline_new("inference-pipeline");
    GstElement* appsrc = make_element("appsrc", "mysrc");
    GstElement* input_capsfilter = make_element("capsfilter", "input_caps");
    GstElement* queue = make_element("queue", "input_queue");
    GstElement* nvvidconv = make_element("nvvidconv", "input_nvvidconv");
    GstElement* nvmm_capsfilter = make_element("capsfilter", "nvmm_caps");
    GstElement* streammux = make_element("nvstreammux", "mux");
    GstElement* infer = make_element("nvinfer", "primary_infer");
    GstElement* osd = make_element("nvdsosd", "onscreendisplay");
    GstElement* converter = make_element("nvvidconv", "output_converter");
    GstElement* output_capsfilter = make_element("capsfilter", "output_caps");
    GstElement* appsink = make_element("appsink", "mysink");

    if (!pipeline || !appsrc || !input_capsfilter || !queue || !nvvidconv ||
        !nvmm_capsfilter || !streammux || !infer || !osd ||
        !converter || !output_capsfilter || !appsink) {
        if (pipeline) {
            gst_object_unref(pipeline);
        }
        return nullptr;
    }

    GstCaps* input_caps = gst_caps_new_simple(
        "video/x-raw",
        "format", G_TYPE_STRING, config.format.c_str(),
        "width", G_TYPE_INT, config.width,
        "height", G_TYPE_INT, config.height,
        "framerate", GST_TYPE_FRACTION, config.framerate, 1,
        nullptr);

    const std::string nvmm_caps_str =
        "video/x-raw(memory:NVMM),format=" + config.format +
        ",width=" + std::to_string(config.width) +
        ",height=" + std::to_string(config.height) +
        ",framerate=" + std::to_string(config.framerate) + "/1";
    GstCaps* nvmm_caps = gst_caps_from_string(nvmm_caps_str.c_str());
    GstCaps* output_caps = gst_caps_new_simple(
        "video/x-raw",
        "format", G_TYPE_STRING, config.output_format.c_str(),
        nullptr);

    if (!input_caps || !nvmm_caps || !output_caps) {
        if (input_caps) gst_caps_unref(input_caps);
        if (nvmm_caps) gst_caps_unref(nvmm_caps);
        if (output_caps) gst_caps_unref(output_caps);
        gst_object_unref(pipeline);
        return nullptr;
    }

    g_object_set(
        appsrc,
        "is-live", TRUE,
        "do-timestamp", FALSE,
        "format", GST_FORMAT_TIME,
        "block", TRUE,
        nullptr);
    g_object_set(input_capsfilter, "caps", input_caps, nullptr);
    g_object_set(nvmm_capsfilter, "caps", nvmm_caps, nullptr);
    g_object_set(
        streammux,
        "width", config.width,
        "height", config.height,
        "batch-size", config.batch_size,
        "live-source", TRUE,
        "batched-push-timeout", 33333,
        nullptr);
    g_object_set(infer, "config-file-path", config_path.c_str(), nullptr);
    g_object_set(output_capsfilter, "caps", output_caps, nullptr);
    g_object_set(appsink, "emit-signals", TRUE, nullptr);

    gst_caps_unref(input_caps);
    gst_caps_unref(nvmm_caps);
    gst_caps_unref(output_caps);

    gst_bin_add_many(
        GST_BIN(pipeline),
        appsrc,
        input_capsfilter,
        queue,
        nvvidconv,
        nvmm_capsfilter,
        streammux,
        infer,
        osd,
        converter,
        output_capsfilter,
        appsink,
        nullptr);

    if (!gst_element_link_many(appsrc, input_capsfilter, queue, nvvidconv, nvmm_capsfilter, nullptr)) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to link appsrc input chain");
        gst_object_unref(pipeline);
        return nullptr;
    }

    GstPad* nvmm_src_pad = gst_element_get_static_pad(nvmm_capsfilter, "src");
    GstPad* mux_sink_pad = gst_element_request_pad_simple(streammux, "sink_0");
    if (!nvmm_src_pad || !mux_sink_pad) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to get pads for nvstreammux");
        if (nvmm_src_pad) gst_object_unref(nvmm_src_pad);
        if (mux_sink_pad) gst_object_unref(mux_sink_pad);
        gst_object_unref(pipeline);
        return nullptr;
    }

    if (gst_pad_link(nvmm_src_pad, mux_sink_pad) != GST_PAD_LINK_OK) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to link nvmm input to nvstreammux");
        gst_object_unref(nvmm_src_pad);
        gst_object_unref(mux_sink_pad);
        gst_object_unref(pipeline);
        return nullptr;
    }
    gst_object_unref(nvmm_src_pad);
    gst_object_unref(mux_sink_pad);

    if (!gst_element_link_many(streammux, infer, osd, converter, output_capsfilter, appsink, nullptr)) {
        RCLCPP_ERROR(ros2_node_->get_logger(), "Failed to link inference output chain");
        gst_object_unref(pipeline);
        return nullptr;
    }

    if (config.debug_pipeline) {
        add_stage_probe(this, appsrc, "src", "appsrc:src");
        add_stage_probe(this, input_capsfilter, "src", "input_caps:src");
        add_stage_probe(this, queue, "sink", "input_queue:sink");
        add_stage_probe(this, queue, "src", "input_queue:src");
        add_stage_probe(this, nvvidconv, "src", "input_nvvidconv:src");
        add_stage_probe(this, nvmm_capsfilter, "src", "nvmm_caps:src");
        add_stage_probe(this, streammux, "src", "mux:src");
        add_stage_probe(this, infer, "sink", "nvinfer:sink");
        add_stage_probe(this, infer, "src", "nvinfer:src");
        add_stage_probe(this, osd, "src", "nvdsosd:src");
        add_stage_probe(this, converter, "src", "nvvidconv:src");
        add_stage_probe(this, output_capsfilter, "src", "output_caps:src");
        add_stage_probe(this, appsink, "sink", "appsink:sink");
    }

    return pipeline;
}

void InferenceManager::stop_inference(const std::string& topic_name) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = pipelines_.find(topic_name);
    if (it == pipelines_.end()) {
        RCLCPP_WARN(ros2_node_->get_logger(), "No inference running for topic: %s", topic_name.c_str());
        return;
    }

    auto& pipeline = it->second;
    if (pipeline->running.load()) {
        pipeline->running = false;
        if (pipeline->fd_receiver) {
            pipeline->fd_receiver->stop();
        }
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
    pipeline->callback_data = nullptr;

    pipelines_.erase(it);
    RCLCPP_INFO(ros2_node_->get_logger(), "Stopped inference on topic: %s", topic_name.c_str());
}

void InferenceManager::on_camera_frame(const std::shared_ptr<InferencePipeline>& pipeline,
                                       const ipc::FdFramePacket& packet,
                                       int dmabuf_fd) {
    if (!pipeline || !pipeline->running.load() || !pipeline->pipeline) {
        if (dmabuf_fd >= 0) {
            close(dmabuf_fd);
        }
        return;
    }

    GstElement* appsrc = gst_bin_get_by_name(GST_BIN(pipeline->pipeline), "mysrc");
    if (!appsrc) {
        close(dmabuf_fd);
        return;
    }

    if (packet.pixel_format != ipc::FdReceiver::PIXEL_FORMAT_RGBA) {
        RCLCPP_WARN(ros2_node_->get_logger(), "Unsupported frame format on %s: %u", pipeline->topic_name.c_str(), packet.pixel_format);
        close(dmabuf_fd);
        gst_object_unref(appsrc);
        return;
    }

    if (packet.width != static_cast<uint32_t>(current_config_.width) ||
        packet.height != static_cast<uint32_t>(current_config_.height)) {
        RCLCPP_WARN(
            ros2_node_->get_logger(),
            "Frame size mismatch on %s: expected %dx%d, got %ux%u",
            pipeline->topic_name.c_str(),
            current_config_.width,
            current_config_.height,
            packet.width,
            packet.height);
        close(dmabuf_fd);
        gst_object_unref(appsrc);
        return;
    }

    if (!dmabuf_allocator_ || packet.data_size == 0) {
        close(dmabuf_fd);
        gst_object_unref(appsrc);
        return;
    }

    GstBuffer* gst_buffer = gst_buffer_new();
    if (!gst_buffer) {
        close(dmabuf_fd);
        gst_object_unref(appsrc);
        return;
    }

    GstMemory* memory = gst_dmabuf_allocator_alloc(dmabuf_allocator_, dmabuf_fd, packet.data_size);
    if (!memory) {
        close(dmabuf_fd);
        gst_buffer_unref(gst_buffer);
        gst_object_unref(appsrc);
        return;
    }

    gst_buffer_append_memory(gst_buffer, memory);

    gsize offsets[GST_VIDEO_MAX_PLANES] = {};
    gint strides[GST_VIDEO_MAX_PLANES] = {};
    offsets[0] = 0;
    strides[0] = static_cast<gint>(packet.stride);
    gst_buffer_add_video_meta_full(
        gst_buffer,
        GST_VIDEO_FRAME_FLAG_NONE,
        GST_VIDEO_FORMAT_RGBA,
        packet.width,
        packet.height,
        1,
        offsets,
        strides);

    GST_BUFFER_PTS(gst_buffer) = static_cast<GstClockTime>(packet.stamp_nsec);
    GST_BUFFER_DTS(gst_buffer) = GST_CLOCK_TIME_NONE;
    GST_BUFFER_DURATION(gst_buffer) = gst_util_uint64_scale_int(1, GST_SECOND, std::max(1, current_config_.framerate));

    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = pipelines_.find(pipeline->topic_name);
        if (it != pipelines_.end()) {
            it->second->pending_frames[static_cast<uint64_t>(packet.stamp_nsec)] = FrameIdentity{packet.sequence, packet.stamp_nsec};
            if (it->second->pending_frames.size() > 32) {
                it->second->pending_frames.erase(it->second->pending_frames.begin());
            }
        }
    }

    const GstFlowReturn flow_ret = gst_app_src_push_buffer(GST_APP_SRC(appsrc), gst_buffer);
    if (flow_ret != GST_FLOW_OK) {
        RCLCPP_WARN(ros2_node_->get_logger(), "Failed to push dmabuf to appsrc on %s", pipeline->topic_name.c_str());
    }

    gst_object_unref(appsrc);
}

GstFlowReturn InferenceManager::new_sample_callback(GstAppSink* sink, gpointer user_data) {
    CallbackData* data = static_cast<CallbackData*>(user_data);
    InferenceManager* self = data->manager;
    const std::string topic_name = data->topic_name;

    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) {
        return GST_FLOW_ERROR;
    }

    perception_interfaces::msg::InferenceResult inference_msg;
    inference_msg.camera_topic = topic_name;

    auto now = self->ros2_node_->now();
    inference_msg.stamp.sec = static_cast<int32_t>(now.seconds());
    inference_msg.stamp.nanosec = static_cast<uint32_t>(now.nanoseconds() % 1000000000LL);

    GstBuffer* buffer = gst_sample_get_buffer(sample);
    if (buffer) {
        NvDsBatchMeta* batch_meta = gst_buffer_get_nvds_batch_meta(buffer);
        if (batch_meta) {
            for (NvDsMetaList* frame_meta_list = batch_meta->frame_meta_list;
                 frame_meta_list != nullptr;
                 frame_meta_list = frame_meta_list->next) {
                NvDsFrameMeta* frame_meta = reinterpret_cast<NvDsFrameMeta*>(frame_meta_list->data);
                inference_msg.frame_number = frame_meta->frame_num;
                inference_msg.width = frame_meta->source_frame_width;
                inference_msg.height = frame_meta->source_frame_height;
                inference_msg.source_stamp_nsec = static_cast<int64_t>(frame_meta->buf_pts);

                {
                    std::lock_guard<std::mutex> lock(self->mutex_);
                    auto it = self->pipelines_.find(topic_name);
                    if (it != self->pipelines_.end()) {
                        auto frame_it = it->second->pending_frames.find(frame_meta->buf_pts);
                        if (frame_it != it->second->pending_frames.end()) {
                            inference_msg.sequence = frame_it->second.sequence;
                            inference_msg.source_stamp_nsec = frame_it->second.stamp_nsec;
                            it->second->pending_frames.erase(frame_it);
                        }
                    }
                }

                for (NvDsMetaList* obj_meta_list = frame_meta->obj_meta_list;
                     obj_meta_list != nullptr;
                     obj_meta_list = obj_meta_list->next) {
                    NvDsObjectMeta* obj_meta = reinterpret_cast<NvDsObjectMeta*>(obj_meta_list->data);

                    perception_interfaces::msg::DetectedObject obj_msg;
                    obj_msg.class_name = obj_meta->text_params.display_text ? obj_meta->text_params.display_text : "";
                    obj_msg.confidence = obj_meta->confidence;
                    obj_msg.x_min = static_cast<uint32_t>(std::max(0.0f, obj_meta->rect_params.left));
                    obj_msg.y_min = static_cast<uint32_t>(std::max(0.0f, obj_meta->rect_params.top));
                    obj_msg.width = static_cast<uint32_t>(std::max(0.0f, obj_meta->rect_params.width));
                    obj_msg.height = static_cast<uint32_t>(std::max(0.0f, obj_meta->rect_params.height));
                    inference_msg.objects.push_back(obj_msg);
                }
            }
        }
    }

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

gboolean InferenceManager::bus_callback(GstBus* bus, GstMessage* msg, gpointer data) {
    InferenceManager* self = static_cast<InferenceManager*>(data);
    (void)bus;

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
        case GST_MESSAGE_STATE_CHANGED: {
            if (GST_MESSAGE_SRC(msg) && GST_IS_ELEMENT(GST_MESSAGE_SRC(msg))) {
                GstState old_state;
                GstState new_state;
                GstState pending_state;
                gst_message_parse_state_changed(msg, &old_state, &new_state, &pending_state);
                RCLCPP_DEBUG(
                    self->ros2_node_->get_logger(),
                    "GST state changed: %s %s -> %s",
                    GST_ELEMENT_NAME(GST_MESSAGE_SRC(msg)),
                    gst_element_state_get_name(old_state),
                    gst_element_state_get_name(new_state));
            }
            break;
        }
        default:
            break;
    }

    return TRUE;
}
