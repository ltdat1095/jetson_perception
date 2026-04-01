/**
 * @file ImageCapture.cpp
 * @brief Implementation of ImageCapture class.
 */

#include "ImageCapture.hpp"
#include "utility/Utility.hpp"
#include <stdexcept>
#include <iostream>
#include <cstring>

// Initialize GStreamer if not already done.
static bool gst_initialized = false;

ImageCapture::ImageCapture(const std::string& devicePath, std::function<void(NvBufSurface*)> callback)
    : device_path_(devicePath), callback_(callback) {
    
    if (!gst_initialized) {
        gst_init(nullptr, nullptr);
        gst_initialized = true;
    }

    // Initialize ring buffer
    ring_buffer_.resize(BUFFER_CAPACITY, nullptr);
}

ImageCapture::~ImageCapture() {
    stop();
    if (pipeline_) {
        gst_object_unref(pipeline_);
        pipeline_ = nullptr;
    }
}

void ImageCapture::init_pipeline() {
    if (pipeline_) {
        return; 
    }

    // Jetson CSI cameras exposed as /dev/videoN are backed by Argus rather than a
    // directly consumable V4L2 RGB stream, so use nvarguscamerasrc and derive the
    // sensor-id from the video device index.
    // Data stays in GPU/NVMM memory through nvarguscamerasrc and nvvidconv.
    const int sensor_id = Utility::get_device_index(device_path_);
    if (sensor_id < 0) {
        throw std::runtime_error("Failed to derive sensor-id from device path: " + device_path_);
    }

    std::string pipeline_desc =
        "nvarguscamerasrc sensor-id=" + std::to_string(sensor_id) + " ! "
        "video/x-raw(memory:NVMM),width=1920,height=1080,framerate=30/1,format=NV12 ! "
        "nvvidconv ! "
        "video/x-raw(memory:NVMM),format=RGBA ! "
        "appsink name=mysink emit-signals=true max-buffers=1 drop=true";

    GError* error = nullptr;
    pipeline_ = gst_parse_launch(pipeline_desc.c_str(), &error);

    if (error) {
        std::string err_msg = "Failed to create pipeline: " + std::string(error->message);
        g_error_free(error);
        throw std::runtime_error(err_msg);
    }

    if (!pipeline_) {
        throw std::runtime_error("Failed to create pipeline: Unknown error");
    }

    // Get the appsink element
    sink_ = gst_bin_get_by_name(GST_BIN(pipeline_), "mysink");
    if (!sink_) {
        gst_object_unref(pipeline_);
        pipeline_ = nullptr;
        throw std::runtime_error("Failed to get appsink element from pipeline");
    }

    // Set appsink callback
    GstAppSinkCallbacks callbacks = {nullptr, nullptr, new_sample_callback};
    gst_app_sink_set_callbacks(GST_APP_SINK(sink_), &callbacks, this, nullptr); // no destroy notify
    
    // Release the sink reference obtained by gst_bin_get_by_name (pipeline still holds it)
    gst_object_unref(sink_);
}

void ImageCapture::start() {
    if (running_) {
        return;
    }

    // Initialize pipeline if not already
    try {
        init_pipeline();
    } catch (const std::exception& e) {
        std::cerr << "[ImageCapture] Error initializing pipeline: " << e.what() << std::endl;
        throw;
    }

    running_ = true;
    
    // Start worker thread
    worker_thread_ = std::thread(&ImageCapture::worker_loop, this);

    // Start pipeline
    GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
        running_ = false;
        if (worker_thread_.joinable()) worker_thread_.join();
        throw std::runtime_error("Failed to start pipeline (set state to PLAYING)");
    }
    
    pipeline_running_ = true;
    std::cout << "[ImageCapture] Pipeline started for device: " << device_path_ << std::endl;
}

void ImageCapture::stop() {
    if (!running_) {
        return;
    }

    std::cout << "[ImageCapture] Stopping..." << std::endl;
    running_ = false;
    pipeline_running_ = false;

    // Wake up worker thread
    buffer_cv_.notify_all();

    if (pipeline_) {
        gst_element_set_state(pipeline_, GST_STATE_NULL);
    }

    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }

    // Clear buffer
    {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        while (count_ > 0) {
            GstSample* sample = ring_buffer_[head_];
            if (sample) gst_sample_unref(sample);
            ring_buffer_[head_] = nullptr;
            head_ = (head_ + 1) % BUFFER_CAPACITY;
            count_--;
        }
        head_ = 0;
        tail_ = 0;
    }

    std::cout << "[ImageCapture] Stopped." << std::endl;
}

GstFlowReturn ImageCapture::new_sample_callback(GstAppSink* sink, gpointer user_data) {
    ImageCapture* self = static_cast<ImageCapture*>(user_data);
    GstSample* sample = gst_app_sink_pull_sample(GST_APP_SINK(sink));

    if (sample) {
        self->push_sample(sample);
        return GST_FLOW_OK;
    }

    return GST_FLOW_ERROR;
}

void ImageCapture::push_sample(GstSample* sample) {
    std::unique_lock<std::mutex> lock(buffer_mutex_);
    
    if (!running_) {
        gst_sample_unref(sample);
        return;
    }

    // DeepStream/GStreamer samples need to be ref/unref'd to keep them alive
    // Since pull_sample returns a new ref, we own it.

    if (count_ == BUFFER_CAPACITY) {
        // Drop oldest frame
        GstSample* old_sample = ring_buffer_[head_];
        if (old_sample) {
            gst_sample_unref(old_sample);
        }
        ring_buffer_[head_] = sample;
        head_ = (head_ + 1) % BUFFER_CAPACITY;
        tail_ = (tail_ + 1) % BUFFER_CAPACITY;
        // count remains max
        std::cout << "[ImageCapture] Ring buffer full, dropping oldest frame." << std::endl;
    } else {
        ring_buffer_[tail_] = sample;
        tail_ = (tail_ + 1) % BUFFER_CAPACITY;
        count_++;
    }

    lock.unlock();
    buffer_cv_.notify_one();
}

GstSample* ImageCapture::pop_sample() {
    std::unique_lock<std::mutex> lock(buffer_mutex_);
    
    buffer_cv_.wait(lock, [this]() { return count_ > 0 || !running_; });

    if (!running_ && count_ == 0) {
        return nullptr;
    }

    if (count_ > 0) {
        GstSample* sample = ring_buffer_[head_];
        ring_buffer_[head_] = nullptr;
        head_ = (head_ + 1) % BUFFER_CAPACITY;
        count_--;
        return sample;
    }

    return nullptr;
}

void ImageCapture::worker_loop() {
    while (running_) {
        GstSample* sample = pop_sample();
        if (!sample) {
             if (!running_) break;
             continue; 
        }

        // This worker loop runs on the CPU. It does not transform pixels itself;
        // it only reads the GstBuffer metadata and forwards the NvBufSurface
        // handle produced by the GPU-backed pipeline.
        // Process the sample
        GstBuffer* buffer = gst_sample_get_buffer(sample);
        if (buffer) {
            GstMapInfo map;
            if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
                
                // DeepStream exposes the GPU/NVMM surface through the mapped
                // buffer payload. The pixels still live in GPU-managed memory.
                // DeepStream NvBufSurface extraction
                NvBufSurface* surface = (NvBufSurface*)map.data;

                if (surface) {
                    // Invoke user callback
                    if (callback_) {
                        callback_(surface);
                    }
                } else {
                    std::cerr << "[ImageCapture] Failed to get NvBufSurface from buffer." << std::endl;
                }

                gst_buffer_unmap(buffer, &map);
            }
        }

        gst_sample_unref(sample);
    }
}
