/**
 * @file ImageCapture.hpp
 * @brief Header for ImageCapture class using DeepStream/GStreamer.
 *
 * This class captures frames from a camera device using a GStreamer pipeline,
 * buffers them in a thread-safe ring buffer, and delivers them asynchronously
 * via a user-provided callback.
 */

#ifndef IMAGE_CAPTURE_HPP
#define IMAGE_CAPTURE_HPP

#include <string>
#include <functional>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <atomic>
#include <iostream>

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <nvbufsurface.h>
#include <nvbufsurftransform.h>

/**
 * @class ImageCapture
 * @brief Manages camera capture, buffering, and callback invocation.
 */
class ImageCapture {
public:
    /**
     * @brief Constructor.
     * @param devicePath Path to the camera device (e.g., "/dev/video0").
     * @param callback User callback function invoked with captured frames.
     *                 Wait for the callback to convert or process the frame.
     *                 The NvBufSurface* is only valid during the callback.
     */
    ImageCapture(const std::string& devicePath, std::function<void(NvBufSurface*)> callback);

    /**
     * @brief Destructor.
     * Stops the pipeline and thread, cleans up resources.
     */
    ~ImageCapture();

    /**
     * @brief Starts the capture pipeline and worker thread.
     */
    void start();

    /**
     * @brief Stops the capture pipeline and worker thread.
     */
    void stop();

private:
    // GStreamer components
    GstElement* pipeline_ = nullptr;
    GstElement* source_ = nullptr;
    GstElement* sink_ = nullptr;
    GMainLoop* loop_ = nullptr;
    std::thread loop_thread_;

    // Configuration
    std::string device_path_;
    std::function<void(NvBufSurface*)> callback_;

    // Ring Buffer
    static const size_t BUFFER_CAPACITY = 10; // Configurable constant
    std::vector<GstSample*> ring_buffer_;
    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;
    std::mutex buffer_mutex_;
    std::condition_variable buffer_cv_;

    // Worker Thread
    std::thread worker_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> pipeline_running_{false};

    /**
     * @brief Worker thread loop that processes frames from the ring buffer.
     */
    void worker_loop();

    /**
     * @brief Internal helper to initialize GStreamer pipeline.
     */
    void init_pipeline();

    /**
     * @brief GStreamer callback for new samples.
     */
    static GstFlowReturn new_sample_callback(GstAppSink* sink, gpointer user_data);

    /**
     * @brief Push a sample to the ring buffer.
     * @param sample The GstSample to push.
     */
    void push_sample(GstSample* sample);

    /**
     * @brief Pop a sample from the ring buffer.
     * @return GstSample* The oldest sample, or nullptr if empty/stopped.
     */
    GstSample* pop_sample();
};

#endif // IMAGE_CAPTURE_HPP
