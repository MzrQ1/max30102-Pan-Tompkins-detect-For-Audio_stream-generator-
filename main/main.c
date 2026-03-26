

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// MAX30102 配置
#define MAX30102_I2C_ADDR       0x57
#define I2C_MASTER_SCL_IO       18
#define I2C_MASTER_SDA_IO       17
#define I2C_MASTER_FREQ_HZ      400000
#define MAX30102_INT_GPIO       4

// MAX30102 寄存器地址
#define REG_INTR_STATUS_1   0x00
#define REG_INTR_STATUS_2   0x01
#define REG_INTR_ENABLE_1   0x02
#define REG_INTR_ENABLE_2   0x03
#define REG_FIFO_WR_PTR     0x04
#define REG_OVF_COUNTER     0x05
#define REG_FIFO_RD_PTR     0x06
#define REG_FIFO_DATA       0x07
#define REG_FIFO_CONFIG     0x08
#define REG_MODE_CONFIG     0x09
#define REG_SPO2_CONFIG     0x0A
#define REG_LED1_PA         0x0C
#define REG_LED2_PA         0x0D
#define REG_MULTI_LED_CTRL1  0x11
#define REG_MULTI_LED_CTRL2  0x12

// 常量定义
#define SAMPLE_RATE 100
#define MIN_IBI 400
#define MAX_IBI 1200
#define IBI_CHANGE_THRESHOLD 0.4
#define SDNN_WINDOW_SIZE 15

// Pan-Tompkins 峰值检测参数
#define PT_WINDOW_SIZE 8
#define PT_MIN_HR_BPM 40.0f
#define PT_MAX_HR_BPM 220.0f

typedef struct {
    float value;
    int timestamp;
} PPGSample;

// 全局变量
static RingbufHandle_t ppg_ringbuf;
static uint64_t last_peak_time = 0;

// SDNN 计算相关变量
static float ibi_values[SDNN_WINDOW_SIZE];
static int ibi_count = 0;
static int valid_ibi_count = 0;
static float sdnn_values[SDNN_WINDOW_SIZE];
static int sdnn_count = 0;
static int sdnn_valid_count = 0;
static float last_valid_ibi = 0;
static int invalid_ibi_count = 0;
static float current_sdnn = 0;
static float avg_sdnn = 0;

static bool max30102_initialized = false;

// Pan-Tompkins 检测器状态
typedef struct {
    float buffer[PT_WINDOW_SIZE];
    int buf_idx;
    float sum_sq;
    float spki;
    float npki;
    float threshold;
    uint64_t last_peak_time;
    float prev_filtered;
    float prev_integrated;
    float dc_estimate;
    bool initialized;
    int init_count;
} pt_detector_t;

static pt_detector_t pt_det = {0};

// MAX30102 I2C 写寄存器
static esp_err_t max30102_write_reg(uint8_t reg_addr, uint8_t data) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MAX30102_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(1000));
    i2c_cmd_link_delete(cmd);
    return ret;
}

// MAX30102 I2C 读寄存器
static esp_err_t max30102_read_reg(uint8_t reg_addr, uint8_t *data) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MAX30102_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MAX30102_I2C_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, data, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(1000));
    i2c_cmd_link_delete(cmd);
    return ret;
}

// MAX30102 读取 FIFO 数据
static esp_err_t max30102_read_fifo(uint32_t *red, uint32_t *ir) {
    uint8_t fifo_wr_ptr = 0;
    uint8_t fifo_rd_ptr = 0;
    uint8_t fifo_ovf = 0;
    
    esp_err_t ret = max30102_read_reg(REG_FIFO_WR_PTR, &fifo_wr_ptr);
    if (ret != ESP_OK) return ret;
    
    ret = max30102_read_reg(REG_FIFO_RD_PTR, &fifo_rd_ptr);
    if (ret != ESP_OK) return ret;
    
    ret = max30102_read_reg(REG_OVF_COUNTER, &fifo_ovf);
    if (ret != ESP_OK) return ret;
    
    int fifo_count = (fifo_wr_ptr - fifo_rd_ptr) & 0x3F;
    
    if (fifo_count == 0) {
        return ESP_ERR_NOT_FOUND;
    }
    
    uint8_t buffer[6];
    uint8_t reg_addr = REG_FIFO_DATA;
    
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MAX30102_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MAX30102_I2C_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, buffer, 6, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    ret = i2c_master_cmd_begin(I2C_NUM_0, cmd, pdMS_TO_TICKS(1000));
    i2c_cmd_link_delete(cmd);
    
    if (ret == ESP_OK) {
        *red = ((uint32_t)buffer[0] << 16) | ((uint32_t)buffer[1] << 8) | buffer[2];
        *ir = ((uint32_t)buffer[3] << 16) | ((uint32_t)buffer[4] << 8) | buffer[5];
    }
    return ret;
}

// 初始化 MAX30102 传感器
esp_err_t max30102_init(void) {
    ESP_LOGI("MAX30102", "Starting initialization...");
    
    vTaskDelay(pdMS_TO_TICKS(10));
    
    ESP_LOGI("MAX30102", "Configuring I2C (SDA: %d, SCL: %d)", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
    i2c_config_t i2c_config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ
    };
    
    i2c_param_config(I2C_NUM_0, &i2c_config);
    esp_err_t ret = i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
    
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "I2C driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI("MAX30102", "I2C driver installed successfully");
    
    uint8_t part_id = 0;
    ret = max30102_read_reg(0xFF, &part_id);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to read Part ID: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI("MAX30102", "Part ID: 0x%02X", part_id);
    
    ESP_LOGI("MAX30102", "Performing soft reset...");
    ret = max30102_write_reg(REG_MODE_CONFIG, 0x40);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to reset: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    
    ESP_LOGI("MAX30102", "Configuring FIFO...");
    ret = max30102_write_reg(REG_FIFO_CONFIG, 0x40);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to config FIFO: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI("MAX30102", "Configuring SpO2 mode...");
    ret = max30102_write_reg(REG_SPO2_CONFIG, 0x27);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to config SpO2: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI("MAX30102", "Setting LED intensity...");
    ret = max30102_write_reg(REG_LED1_PA, 0x3F);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to set LED1: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = max30102_write_reg(REG_LED2_PA, 0x3F);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to set LED2: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI("MAX30102", "Configuring multi-LED control...");
    ret = max30102_write_reg(REG_MULTI_LED_CTRL1, 0x21);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to config LED ctrl1: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = max30102_write_reg(REG_MULTI_LED_CTRL2, 0x21);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to config LED ctrl2: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI("MAX30102", "Starting SpO2 mode...");
    ret = max30102_write_reg(REG_MODE_CONFIG, 0x03);
    if (ret != ESP_OK) {
        ESP_LOGE("MAX30102", "Failed to start SpO2 mode: %s", esp_err_to_name(ret));
        return ret;
    }
    
    max30102_initialized = true;
    ESP_LOGI("MAX30102", "Initialized successfully!");
    return ESP_OK;
}

// 读取原始 PPG 数据
float max30102_read_ppg(void) {
    static int read_count = 0;
    uint32_t red, ir;

    esp_err_t ret = max30102_read_fifo(&red, &ir);
    if (ret == ESP_OK) {
        read_count++;
        return (float)red;
    } else if (ret == ESP_ERR_NOT_FOUND) {
        return 0.0f;
    } else {
        return 0.0f;
    }
}

// 检查IBI是否有效
static bool is_valid_ibi(float ibi)
{
    if (ibi < MIN_IBI || ibi > MAX_IBI) {
        return false;
    }

    if (last_valid_ibi == 0) {
        return true;
    }

    float change_ratio = fabsf(ibi - last_valid_ibi) / last_valid_ibi;
    if (change_ratio > IBI_CHANGE_THRESHOLD) {
        return false;
    }

    return true;
}

// 添加 IBI 并计算 SDNN
static bool add_ibi_and_calculate_sdnn(float ibi)
{
    if (!is_valid_ibi(ibi)) {
        invalid_ibi_count++;
        if (invalid_ibi_count >= 5) {
            invalid_ibi_count = 0;
        }
        return false;
    }

    ibi_values[ibi_count] = ibi;
    ibi_count = (ibi_count + 1) % SDNN_WINDOW_SIZE;
    valid_ibi_count++;
    last_valid_ibi = ibi;
    invalid_ibi_count = 0;

    float mean = 0;
    int count = 0;
    int win_size = (valid_ibi_count < SDNN_WINDOW_SIZE) ? valid_ibi_count : SDNN_WINDOW_SIZE;
    
    for (int i = 0; i < win_size; i++) {
        int idx = (ibi_count - 1 - i + SDNN_WINDOW_SIZE) % SDNN_WINDOW_SIZE;
        if (ibi_values[idx] > 0) {
            mean += ibi_values[idx];
            count++;
        }
    }
    
    if (count >= 2) {
        mean /= count;
        float sum_squares = 0;
        for (int i = 0; i < win_size; i++) {
            int idx = (ibi_count - 1 - i + SDNN_WINDOW_SIZE) % SDNN_WINDOW_SIZE;
            if (ibi_values[idx] > 0) {
                float diff = ibi_values[idx] - mean;
                sum_squares += diff * diff;
            }
        }
        current_sdnn = sqrtf(sum_squares / count);
    }

    sdnn_values[sdnn_count] = current_sdnn;
    sdnn_count = (sdnn_count + 1) % SDNN_WINDOW_SIZE;
    sdnn_valid_count++;

    if (sdnn_valid_count >= SDNN_WINDOW_SIZE) {
        float sum = 0;
        int sdnn_cnt = 0;
        for (int i = 0; i < SDNN_WINDOW_SIZE; i++) {
            if (sdnn_values[i] > 0) {
                sum += sdnn_values[i];
                sdnn_cnt++;
            }
        }
        avg_sdnn = sdnn_cnt > 0 ? sum / sdnn_cnt : 0;
    }
    
    return valid_ibi_count >= 2;
}

// Pan-Tompkins 峰值检测
static bool pt_detect_peak(float ppg_value, float *out_ibi, uint64_t *out_timestamp)
{
    uint64_t current_time = esp_timer_get_time() / 1000;

    if (ppg_value <= 0) {
        return false;
    }

    static const float ALPHA_HP = 0.95f;
    pt_det.dc_estimate = ALPHA_HP * pt_det.dc_estimate + (1.0f - ALPHA_HP) * ppg_value;
    float ac_only = ppg_value - pt_det.dc_estimate;

    float derivative = ac_only - pt_det.prev_filtered;
    pt_det.prev_filtered = ac_only;

    float squared = derivative * derivative;

    float old_val = pt_det.buffer[pt_det.buf_idx];
    pt_det.buffer[pt_det.buf_idx] = squared;
    pt_det.sum_sq = pt_det.sum_sq - old_val + squared;
    
    if (pt_det.sum_sq < 0 || isnan(pt_det.sum_sq) || isinf(pt_det.sum_sq)) {
        pt_det.sum_sq = 0;
    }
    
    pt_det.buf_idx = (pt_det.buf_idx + 1) % PT_WINDOW_SIZE;

    float integrated = pt_det.sum_sq / PT_WINDOW_SIZE;
    
    if (isnan(integrated) || isinf(integrated)) {
        integrated = 0;
    }

    if (!pt_det.initialized) {
        pt_det.init_count++;
        if (pt_det.init_count > PT_WINDOW_SIZE * 4) {
            float sum = 0;
            int valid_cnt = 0;
            for (int i = 0; i < PT_WINDOW_SIZE; i++) {
                if (pt_det.buffer[i] > 0) {
                    sum += pt_det.buffer[i];
                    valid_cnt++;
                }
            }
            
            float avg_int = (valid_cnt > 0) ? (sum / valid_cnt) : 100.0f;
            
            pt_det.npki = avg_int * 0.3f;
            pt_det.spki = avg_int * 2.0f;
            if (pt_det.spki < pt_det.npki) {
                pt_det.spki = pt_det.npki * 2.0f;
            }
            pt_det.threshold = pt_det.npki + 0.25f * (pt_det.spki - pt_det.npki);
            pt_det.initialized = true;
            pt_det.last_peak_time = current_time;
            pt_det.prev_integrated = avg_int; // Use avg_int instead of integrated to avoid large values
            printf("PT Init: avg_int=%.1f,npki=%.1f,spki=%.1f,th=%.1f,cnt=%d\n", 
                   avg_int, pt_det.npki, pt_det.spki, pt_det.threshold, valid_cnt);
        }
        return false;
    }

    static int debug_cnt = 0;
    debug_cnt++;
    if (debug_cnt % 200 == 0) {
        printf("DC=%.0f,AC=%.1f,der=%.1f,int=%.1f,th=%.1f\n", 
               pt_det.dc_estimate, ac_only, derivative, integrated, pt_det.threshold);
    }

    bool peak_detected = false;
    uint32_t min_rr_interval = (uint32_t)(60000.0f / PT_MAX_HR_BPM);

    if (debug_cnt <= 500) {
        printf("DEBUG: AC=%.1f,der=%.1f,int=%.1f,th=%.1f,prev_int=%.1f,rr=%llu\n",
               ac_only, derivative, integrated, pt_det.threshold, pt_det.prev_integrated,
               (current_time - pt_det.last_peak_time));
    }

    // 检测手指是否离开传感器（DC值异常低）
    if (pt_det.dc_estimate < 2000000 || ppg_value < 1000000) {
        if (pt_det.initialized) {
            printf("FINGER_OFF: Resetting detector\n");
            memset(&pt_det, 0, sizeof(pt_detector_t));
            pt_det.buffer[0] = 0;
            pt_det.buf_idx = 0;
            pt_det.sum_sq = 0;
            pt_det.spki = 0;
            pt_det.npki = 0;
            pt_det.threshold = 0;
            pt_det.last_peak_time = current_time;
            pt_det.prev_filtered = 0;
            pt_det.prev_integrated = 0;
            pt_det.dc_estimate = ppg_value;
            pt_det.initialized = false;
            pt_det.init_count = 0;
        }
        return false;
    }

    if (integrated < pt_det.prev_integrated &&
        pt_det.prev_integrated > pt_det.threshold &&
        (current_time - pt_det.last_peak_time) > min_rr_interval) {
        
        peak_detected = true;
        
        float peak_val = pt_det.prev_integrated;
        if (peak_val < 0 || isnan(peak_val) || isinf(peak_val)) {
            peak_val = pt_det.spki;
        }
        pt_det.spki = 0.125f * peak_val + 0.875f * pt_det.spki;
        if (pt_det.spki < pt_det.npki) {
            pt_det.spki = pt_det.npki * 2.0f;
        }
        pt_det.threshold = pt_det.npki + 0.25f * (pt_det.spki - pt_det.npki);
        if (pt_det.threshold < 0 || isnan(pt_det.threshold) || isinf(pt_det.threshold)) {
            pt_det.threshold = pt_det.npki + 0.25f * (pt_det.spki - pt_det.npki);
            if (pt_det.threshold < 0) {
                pt_det.threshold = 1000.0f;
            }
        }
        
        if (out_ibi && out_timestamp && pt_det.last_peak_time > 0) {
            *out_ibi = (float)(current_time - pt_det.last_peak_time);
            *out_timestamp = current_time;
        }
        
        pt_det.last_peak_time = current_time;
    } else if (integrated < pt_det.threshold * 0.5f) {
        pt_det.npki = 0.125f * integrated + 0.875f * pt_det.npki;
        if (pt_det.npki > pt_det.spki) {
            pt_det.npki = pt_det.spki * 0.5f;
        }
        pt_det.threshold = pt_det.npki + 0.25f * (pt_det.spki - pt_det.npki);
        if (pt_det.threshold < 0 || isnan(pt_det.threshold) || isinf(pt_det.threshold)) {
            pt_det.threshold = pt_det.npki + 0.25f * (pt_det.spki - pt_det.npki);
            if (pt_det.threshold < 0) {
                pt_det.threshold = 1000.0f;
            }
        }
    }

    pt_det.prev_integrated = integrated;

    return peak_detected;
}

// 处理PPG样本并检测峰值
static bool process_ppg_sample(float ppg_value, float *out_ibi, uint64_t *out_timestamp)
{
    return pt_detect_peak(ppg_value, out_ibi, out_timestamp);
}

// 心率计算任务
void hr_calculation_task(void *pvParameters) {
    ESP_LOGI("HR_TASK", "IBI,SDNN,TIMESTAMP");
    int sample_cnt = 0;
    int peak_cnt = 0;
    int ibi_cnt = 0;
    
    while (1) {
        size_t item_size;
        PPGSample *sample;

        while ((sample = (PPGSample *)xRingbufferReceive(ppg_ringbuf, &item_size, pdMS_TO_TICKS(0))) != NULL) {
            float ppg_value = sample->value;
            sample_cnt++;
            
            if (sample_cnt % 100 == 0) {
                printf("Samples:%d,Peaks:%d,IBIs:%d,Value:%.0f\n", sample_cnt, peak_cnt, ibi_cnt, ppg_value);
            }
            
            if (ppg_value > 0) {
                float ibi = 0;
                uint64_t timestamp = 0;
                
                bool has_peak = process_ppg_sample(ppg_value, &ibi, &timestamp);
                if (has_peak) {
                    peak_cnt++;
                    printf("PEAK! IBI=%.2f,TS=%llu\n", ibi, timestamp);
                    
                    bool has_sdnn = add_ibi_and_calculate_sdnn(ibi);
                    if (has_sdnn) {
                        ibi_cnt++;
                        float sdnn = (sdnn_valid_count >= SDNN_WINDOW_SIZE) ? avg_sdnn : current_sdnn;
                        printf("OUTPUT: %.2f,%.2f,%llu\n", ibi, sdnn, timestamp);
                    }
                }
            }

            vRingbufferReturnItem(ppg_ringbuf, (void *)sample);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void) {
    ESP_LOGI("MAIN", "Starting system initialization...");
    
    ESP_LOGI("MAIN", "Initializing MAX30102 sensor...");
    esp_err_t ret = max30102_init();
    if (ret != ESP_OK) {
        ESP_LOGE("MAIN", "MAX30102 init failed, using simulation mode: %s", esp_err_to_name(ret));
    } else {
        ESP_LOGI("MAIN", "MAX30102 sensor initialized successfully");
    }
    
    ESP_LOGI("MAIN", "Creating RingBuffer...");
    size_t ringbuf_size = 1000 * sizeof(PPGSample);
    ppg_ringbuf = xRingbufferCreate(ringbuf_size, RINGBUF_TYPE_NOSPLIT);
    
    if (ppg_ringbuf == NULL) {
        ESP_LOGE("MAIN", "Failed to create ringbuffer, trying smaller size...");
        ringbuf_size = 500 * sizeof(PPGSample);
        ppg_ringbuf = xRingbufferCreate(ringbuf_size, RINGBUF_TYPE_NOSPLIT);
        
        if (ppg_ringbuf == NULL) {
            ESP_LOGE("MAIN", "Failed to create ringbuffer even with smaller size");
            return;
        }
        ESP_LOGI("MAIN", "Created ringbuffer with smaller size: %zu bytes", ringbuf_size);
    } else {
        ESP_LOGI("MAIN", "RingBuffer created successfully: %zu bytes", ringbuf_size);
    }
    
    ESP_LOGI("MAIN", "Creating HR calculation task...");
    xTaskCreatePinnedToCore(hr_calculation_task, "hr_calc_task", 4096, NULL, 5, NULL, 1);
    ESP_LOGI("MAIN", "HR calculation task created on Core 1");
    
    ESP_LOGI("MAIN", "System initialization completed");
    ESP_LOGI("MAIN", "====================================");
    ESP_LOGI("MAIN", "System Status:");
    ESP_LOGI("MAIN", "- MAX30102: %s", max30102_initialized ? "ACTIVE" : "SIMULATION");
    ESP_LOGI("MAIN", "- I2C Pins: SDA=%d, SCL=%d", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
    ESP_LOGI("MAIN", "- Sample Rate: %d Hz", SAMPLE_RATE);
    ESP_LOGI("MAIN", "- SDNN Window: %d samples", SDNN_WINDOW_SIZE);
    ESP_LOGI("MAIN", "====================================");
    
    int timestamp = 0;
    while (1) {
        PPGSample sample;

        if (max30102_initialized) {
            sample.value = max30102_read_ppg();
        } else {
            float t = timestamp / (float)SAMPLE_RATE;
            sample.value = 50000.0 + 10000.0 * sin(2 * M_PI * 1.2 * t);
        }
        sample.timestamp = timestamp;

        xRingbufferSend(ppg_ringbuf, (void *)&sample, sizeof(PPGSample), pdMS_TO_TICKS(10));

        timestamp++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
