/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file main.cpp
 * @brief Main application entry point for accelerometer inferencing using Edge Impulse SDK on Zephyr.
 */

// --- Zephyr RTOS includes ---
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

// --- Edge Impulse SDK includes ---
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

// --- Constants and Macros ---
#define STANDARD_GRAVITY 9.80665f

// Sampling parameters
// Note: This frequency should match the data collection frequency in Edge Impulse Studio.
#define SAMPLING_RATE_HZ            104
#define SAMPLING_PERIOD_MS          (1000 / SAMPLING_RATE_HZ)

// Compile-time check for expected sensor axis count
#if EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME != 3
#error "This implementation assumes 3-axis accelerometer data."
#endif

// Calculate the number of samples needed per inference window
#define NUM_SAMPLES_PER_INFERENCE   (EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE / EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME)

// Register the logging module
LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

// --- Global Variables and Device Definitions ---

// Static buffer to hold the features for one inference window
static float features_buffer[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

// --- Function Prototypes ---
static int init_accel_sensor(const struct device *dev);
static void collect_sensor_data(const struct device *dev);
static void run_inference(void);
static int raw_feature_get_data(size_t offset, size_t length, float *out_ptr);

// --- Main Application Entry Point ---
extern "C" int main(void)
{
    // Retrieve device pointers from the device tree
    const struct device *const accel_sensor = DEVICE_DT_GET(DT_ALIAS(accel0));
    const struct device *const i2c_dev = DEVICE_DT_GET(DT_ALIAS(sensor_i2c));

    // Small delay to ensure the serial console is ready for logging
    k_sleep(K_MSEC(1000)); // Give some time for serial terminal to catch up

    // 1. Verify that the I2C bus driver is ready
    if (!device_is_ready(i2c_dev)) {
        LOG_ERR("I2C bus %s is not ready!", i2c_dev->name);
        return 0;
    }

    // 2. Set up the sensor
    if (init_accel_sensor(accel_sensor) != 0) {
        LOG_ERR("Sensor setup failed. Please check wiring and I2C address.");
        return 0;
    }

    // 3. Main loop for data collection and inference
    while (1) {
        // --- Phase 1: Collect data for one inference window ---
        collect_sensor_data(accel_sensor);

        // --- Phase 2: Run inference on the collected data ---
        run_inference();
    }

    return 0; // Should not be reached
}

// --- Function Definitions ---

/**
 * @brief Initializes the accelerometer sensor.
 */
static int init_accel_sensor(const struct device *dev)
{
    if (!device_is_ready(dev)) {
        LOG_ERR("Accelerometer: Device is not ready.");
        return -1;
    }
    LOG_INF("Accelerometer: Device is ready.");
    return 0;
}

/**
 * @brief Collects sensor data for one inference window.
 */
static void collect_sensor_data(const struct device *dev)
{
    struct sensor_value accel[3];

    LOG_INF("Collecting %d samples for the next inference...", NUM_SAMPLES_PER_INFERENCE);

    for (uint32_t i = 0; i < NUM_SAMPLES_PER_INFERENCE; i++) {
        // Record the start time of the sample to maintain the sampling rate
        int64_t start_time_ms = k_uptime_get();

        // Fetch the latest sample from the sensor
        if (sensor_sample_fetch(dev) == 0) {
            sensor_channel_get(dev, SENSOR_CHAN_ACCEL_XYZ, accel);

            // Convert sensor values to units expected by the model (usually m/s^2 or g)
            // Here we convert to g (gravity units) as is common in Edge Impulse
            size_t current_index = i * EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME;
            features_buffer[current_index + 0] = (float)sensor_value_to_double(&accel[0]) / STANDARD_GRAVITY;
            features_buffer[current_index + 1] = (float)sensor_value_to_double(&accel[1]) / STANDARD_GRAVITY;
            features_buffer[current_index + 2] = (float)sensor_value_to_double(&accel[2]) / STANDARD_GRAVITY;
        } else {
            LOG_WRN("Failed to read sensor data, retrying sample %u...", i);
            i--; // Decrement counter to retry fetching this sample
        }

        // Calculate how long to sleep to match the target sampling period
        int64_t processing_time_ms = k_uptime_get() - start_time_ms;
        int sleep_time_ms = SAMPLING_PERIOD_MS - (int)processing_time_ms;
        if (sleep_time_ms > 0) {
            k_sleep(K_MSEC(sleep_time_ms));
        }
    }
    LOG_INF("Data collection complete.");
}

/**
 * @brief Runs inference on the collected data and prints the results.
 */
static void run_inference(void)
{
    // Create a signal object to wrap the data buffer
    signal_t features_signal;
    features_signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
    features_signal.get_data = &raw_feature_get_data;

    ei_impulse_result_t result = {0};

    // Run the classifier (DSP + Neural Network)
    EI_IMPULSE_ERROR res = run_classifier(&features_signal, &result, false);

    if (res != EI_IMPULSE_OK) {
        LOG_ERR("Classifier returned error: %d", res);
    } else {
        LOG_INF("Predictions (DSP: %d ms, Classification: %d ms, Anomaly: %d ms):",
                result.timing.dsp, result.timing.classification, result.timing.anomaly);
        // Print the probability for each class
        for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
            LOG_INF("    %s: %.5f", result.classification[ix].label,
                                    (double)result.classification[ix].value);
        }
#if EI_CLASSIFIER_HAS_ANOMALY == 1
        LOG_INF("    anomaly score: %.3f", (double)result.anomaly);
#endif
    }
}

/**
 * @brief Callback function to provide raw sample data to the Edge Impulse SDK.
 *
 * This function is called by the classifier to get slices of the feature buffer.
 *
 * @param offset Starting index of the data to fetch.
 * @param length Number of float values to fetch.
 * @param out_ptr Pointer to the buffer where the data should be copied.
 * @return 0 on success.
 */
int raw_feature_get_data(size_t offset, size_t length, float *out_ptr)
{
    // Copy the requested data from the static features buffer to the SDK's buffer
    memcpy(out_ptr, features_buffer + offset, length * sizeof(float));
    return 0;
}