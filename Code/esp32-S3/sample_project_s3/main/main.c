


/*
*FIRMWARE V 1.0
*/





#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_cache.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "hal/dma_types.h"
#include "soc/gdma_struct.h"
#include "soc/gpio_sig_map.h"
#include "soc/lcd_cam_struct.h"
#include "soc/system_reg.h"

#include "esp_private/spi_master_internal.h"
#include "hal/rmt_types.h"

#include "driver/rmt_tx.h"


#include "led_strip_rmt_encoder.h"

/*// include #include "esp_heap_caps.h" in led_strip_spi_dev.c or it will give error. 
// Also change CMakeList.txt to idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "." 
                                 "C:/esp/v6.0.1/esp-idf/examples/peripherals/rmt/led_strip/main"
                    )*/


// --- Networking Includes ---
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include <fcntl.h> // For non-blocking socket manipulation


static const char *TAG = "spectrometer_main";

esp_err_t spi_device_replay_multi_trans(spi_device_handle_t handle,spi_multi_transaction_t *seg_trans_desc,uint32_t ticks_to_wait);
esp_err_t spi_device_release_multi_trans(spi_device_handle_t handle, spi_multi_transaction_t *seg_trans_desc);
/*'spi_device_replay_multi_trans' function is a function which I have pasted in spi_master.c located at "C:\esp\v6.0.1\esp-idf\components\esp_driver_spi\src\gpspi\spi_master.c".
The function is not part of the public API, but it is used to replay a series of SPI transactions that have been previously queued. 
It takes a handle to the SPI device, a pointer to an array of transaction descriptors, and a timeout value in ticks. The function will block until all transactions have been completed or the timeout has expired.
Instead of re-building and re-validating multi-segment SPI descriptor blocks (like the function 'spi_device_queue_multi_trans') on every burst, it quickly queues a pre-initialized and pre-linked persistent 
transaction private structure( which is already initialized and linked using 'spi_device_queue_multi_trans' function , once for each buffer) directly into the SPI master driver queue and triggers the background bus request.
Here is the function definition of 'spi_device_replay_multi_trans':


esp_err_t SPI_MASTER_ATTR spi_device_replay_multi_trans(spi_device_handle_t handle, spi_multi_transaction_t *seg_trans_desc, uint32_t ticks_to_wait)
{
    // Retrieve the persistent descriptor we saved in Patch 1
    spi_sct_trans_priv_t *saved_desc = (spi_sct_trans_priv_t *)seg_trans_desc->base.user; 
    
    // Safety check to prevent FreeRTOS NULL pointer panic
    if (saved_desc == NULL) {
        return ESP_ERR_INVALID_STATE; 
    }

    BaseType_t r = xQueueSend(handle->trans_queue, (void *)saved_desc, ticks_to_wait);
    if (!r) {
        return ESP_ERR_TIMEOUT;
    }

    // Trigger the ISR to fire the hardware immediately
    esp_err_t ret = spi_bus_lock_bg_request(handle->dev_lock);
    return ret;
}



and in spi_master.c , I have commented some line in function spi_post_sct_trans()
So the orignal function was:
static void SPI_MASTER_ISR_ATTR spi_post_sct_trans(spi_host_t *host)
{
    if (host->cur_sct_trans.rx_seg_head == NULL) {
        assert(host->cur_sct_trans.rx_used_desc_num == 0);
    }

    free(host->cur_sct_trans.sct_conf_buffer);
    portENTER_CRITICAL_ISR(&host->spinlock);
    spi_hal_sct_tx_dma_desc_recycle(&host->sct_desc_pool, host->cur_sct_trans.tx_used_desc_num);
    spi_hal_sct_rx_dma_desc_recycle(&host->sct_desc_pool, host->cur_sct_trans.rx_used_desc_num);
    portEXIT_CRITICAL_ISR(&host->spinlock);
    if (host->device[host->cur_cs]->cfg.post_cb) {
       host->device[host->cur_cs]->cfg.post_cb((spi_transaction_t *)host->cur_sct_trans.sct_trans_desc_head);
    }

    host->cur_cs = DEV_NUM_MAX;
}




esp_err_t SPI_MASTER_ATTR spi_device_release_multi_trans(spi_device_handle_t handle, spi_multi_transaction_t *seg_trans_desc)
{
    if (handle == NULL || seg_trans_desc == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    spi_sct_trans_priv_t *saved_desc = (spi_sct_trans_priv_t *)seg_trans_desc->base.user;
    if (saved_desc == NULL) {
        // Nothing was ever primed for this segment array — nothing to release.
        return ESP_ERR_INVALID_STATE;
    }

    // Return the conf_buffer that was malloc'd in spi_device_queue_multi_trans.
    free(saved_desc->sct_conf_buffer);

    // Return the DMA descriptors to the pool.
    portENTER_CRITICAL(&handle->host->spinlock);
    spi_hal_sct_tx_dma_desc_recycle(&handle->host->sct_desc_pool, saved_desc->tx_used_desc_num);
    spi_hal_sct_rx_dma_desc_recycle(&handle->host->sct_desc_pool, saved_desc->rx_used_desc_num);
    portEXIT_CRITICAL(&handle->host->spinlock);

    // Free the persistent copy itself (the "NEW HACK" malloc from queue_multi_trans).
    free(saved_desc);
    seg_trans_desc->base.user = NULL;

    return ESP_OK;
}
*/
#define SAMPLES_TO_SEND 288


/* LED control on the breakout. */
#define GPIO_LED_UVA   4
#define GPIO_LED_WHITE 5
#define GPIO_LED_NIR   6

/* SPI pins(we are using iomux for fspi but pins are named gpio for consistency). */
#define GPIO_SPI_CS      10
#define GPIO_SPI_MOSI    11
#define GPIO_SPI_SCLK    12
#define GPIO_SPI_MISO    13

#define GPIO_CLK 16

/* Sensor data pins*/
#define GPIO_ST_SIGNAL  7
#define GPIO_EOS_SIGNAL 15


/* LCD data pins( ftdi channel 1 in 245 async fifo mode). */
#define GPIO_AD0   21
#define GPIO_AD1   47
#define GPIO_AD2   48
#define GPIO_AD3   35
#define GPIO_AD4   36
#define GPIO_AD5   37
#define GPIO_AD6   39
#define GPIO_AD7   40
#define GPIO_LCD_TXE 41
#define GPIO_LCD_WR 42


/* uart data pins (ftdi channel 2). */
#define GPIO_UART_TX 43 //tx of esp, rx of ftdi
#define GPIO_UART_RX 44 //rx of esp, tx of ftdi


/*other pins*/
#define GPIO_FT_EN 14
#define GPIO_LED   38  // RGB LED ON ESP32S3
#define GPIO_MODE  17  //high = wired(ftdi), low = wireless(wifi)
#define GPIO_BREAKOUT_EN 1





#include "esp_cpu.h"
/*

        BETTER METHOD TO PUT DELAY
        USE this instead of esp_rom_delay_us() function which is only usable for integral delays in us.  
        
*/
static inline void IRAM_ATTR delay_ns(uint32_t ns) {
    // 240 MHz CPU: 240 cycles per microsecond -> 0.24 cycles per nanosecond
    uint32_t start = esp_cpu_get_cycle_count();
    uint32_t cycles = (ns * 240) / 1000;
    while ((esp_cpu_get_cycle_count() - start) < cycles) {
        // Busy wait
    }
}




/*

SOME REAL SHIT IS ABOUT TO HAPPEN 
This is the LEDC peripheral we use to get the CLK of the sensor. The time period is same as the minimum we are able to acheive using the SPI SCT ,i.e. 1.4us per SPI transaction. 
Please see the ESP32S3 Technical refernce Manual carefully.

*/
#include "driver/ledc.h"

#define LEDC_OUTPUT_IO          (GPIO_CLK)       // Replace with your desired free GPIO
#define LEDC_MODE               LEDC_LOW_SPEED_MODE
#define LEDC_TIMER              LEDC_TIMER_0
#define LEDC_CHANNEL            LEDC_CHANNEL_0
#define LEDC_DUTY_RES           LEDC_TIMER_4_BIT  // 10-bit resolution (0-1023)
#define LEDC_FREQUENCY          (714285)             // 1.4 us period
#define LEDC_DUTY_50_PERCENT    (8)              // 50% duty cycle (2^10 * 0.5)

void init_ledc_clock(void)
{
    // 1. Configure the LEDC timer
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .timer_num        = LEDC_TIMER,
        .duty_resolution  = LEDC_DUTY_RES,
        .freq_hz          = LEDC_FREQUENCY,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // 2. Configure the LEDC channel to drive the GPIO pin
    ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_MODE,
        .channel        = LEDC_CHANNEL,
        .timer_sel      = LEDC_TIMER,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = LEDC_OUTPUT_IO,
        .duty           = LEDC_DUTY_50_PERCENT,
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
}

/**
* __________________________________________                                             
*              Wi-Fi AP configuration 
* _____________________________________________
*/
  




#define WIFI_SSID       "SPECTROMETER_WIFI"
#define WIFI_PASS       "password123"
#define UDP_PORT        3333

static int udp_sock = -1;
static struct sockaddr_in pc_target_addr; 
static bool is_pc_connected = false;



/**
 * _________________________________________
 *                 RGB LED SETUP
 * __________________________________________
 */


//run in esp-idf terminl :  idf.py add-dependency espressif/led_strip^2.5.4
/* include #include "esp_heap_caps.h" in led_strip_spi_dev.c or it will give error. 
 Also change CMakeList.txt to
  idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "." 
                                 "C:/esp/v6.0.1/esp-idf/examples/peripherals/rmt/led_strip/main"
                    )
*/

#define RMT_LED_STRIP_RESOLUTION_HZ 10000000 // 10MHz resolution, 1 tick = 0.1us
#define RMT_LED_STRIP_GPIO_NUM      38       // Set to GPIO 38 for the onboard LED

#define EXAMPLE_LED_NUMBERS         1        // Only 1 LED on board


rmt_channel_handle_t led_chan = NULL;
rmt_encoder_handle_t led_encoder = NULL;


static const char *TAG_LED = "onboard_led";

static uint8_t led_strip_pixels[EXAMPLE_LED_NUMBERS * 3];

void configure_onboard_led(rmt_channel_handle_t *ret_chan, rmt_encoder_handle_t *ret_encoder)
{
    // 1. Create RMT TX channel on GPIO 38
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = RMT_LED_STRIP_GPIO_NUM,
        .mem_block_symbols = 64,
        .resolution_hz = RMT_LED_STRIP_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config, ret_chan));

    // 2. Install the LED strip encoder
    led_strip_encoder_config_t encoder_config = {
        .resolution = RMT_LED_STRIP_RESOLUTION_HZ,
        .led_model=LED_MODEL_WS2812,

    };
    ESP_ERROR_CHECK(rmt_new_led_strip_encoder(&encoder_config, ret_encoder));

    // 3. Enable the RMT channel
    ESP_ERROR_CHECK(rmt_enable(*ret_chan));
}


//To change colour of the rgb led 
void set_onboard_led_color(rmt_channel_handle_t chan, rmt_encoder_handle_t encoder, uint8_t red, uint8_t green, uint8_t blue)
{
    // SK68XX/WS2812 typically expects GRB byte order layout in the pixel buffer
// Correct: GRB
    led_strip_pixels[0] = green;
    led_strip_pixels[1] = red;
    led_strip_pixels[2] = blue;

    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    
    // Transmit data via RMT
    ESP_ERROR_CHECK(rmt_transmit(chan, encoder, led_strip_pixels, sizeof(led_strip_pixels), &tx_config));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(chan, portMAX_DELAY));
}




/*
*
* _____________________________________________
*                 MODE STATE and GPIO SETUP
* _____________________________________________
*/


// Global variable to hold the mode state read from GPIO_MODE.
//high = wired(ftdi), low = wireless(wifi)
uint8_t mode_state;

/*GPIO setup for OTHER PINS*/
void setup_gpio_output(void) {
    // 1. Reset the pin (Clears previous MUX settings like UART/SPI/Pull-ups)
    gpio_reset_pin(GPIO_ST_SIGNAL);
    gpio_reset_pin(GPIO_EOS_SIGNAL);
    gpio_reset_pin(GPIO_BREAKOUT_EN);
    //gpio_reset_pin(GPIO_LED);
    gpio_reset_pin(GPIO_MODE);
    gpio_reset_pin(GPIO_FT_EN);
    gpio_reset_pin(GPIO_LED_UVA);
    gpio_reset_pin(GPIO_LED_WHITE);
    gpio_reset_pin(GPIO_LED_NIR);
    //gpio_reset_pin(GPIO_LCD_TXE);
    gpio_reset_pin(GPIO_UART_RX);
    gpio_reset_pin(GPIO_UART_TX);
    //gpio_reset_pin(GPIO_TEST);

     // 2. Set as Output
    gpio_set_direction(GPIO_ST_SIGNAL, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_EOS_SIGNAL, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_BREAKOUT_EN, GPIO_MODE_OUTPUT);
    //gpio_set_direction(GPIO_LED, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_MODE, GPIO_MODE_INPUT); // This pin is used to read the mode, so set it as input
    gpio_set_direction(GPIO_FT_EN, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_LED_UVA, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_LED_WHITE, GPIO_MODE_OUTPUT);
    gpio_set_direction(GPIO_LED_NIR, GPIO_MODE_OUTPUT);
    //gpio_set_direction(GPIO_LCD_TXE, GPIO_MODE_OUTPUT);
   // gpio_set_direction(GPIO_TEST,GPIO_MODE_INPUT);


    gpio_set_level(GPIO_ST_SIGNAL, 0);
    gpio_set_level(GPIO_EOS_SIGNAL, 0);
    gpio_set_level(GPIO_BREAKOUT_EN, 1);        
    gpio_set_level(GPIO_LED_UVA, 0);
    gpio_set_level(GPIO_LED_WHITE, 0);
    gpio_set_level(GPIO_LED_NIR, 0);
    //gpio_set_level(GPIO_LCD_TXE, 0);
    

    esp_rom_delay_us(1000000); // Tiny delay to ensure the pin states are stable before reading the mode


    // 3. Read the GPIO_MODE pin state (0 or 1)
    mode_state = gpio_get_level(GPIO_MODE);
    


    // 4. Decide what to do with the other output pins based on the mode state
    if (mode_state == 1) {
        // --- ACTION WHEN MODE IS HIGH ---
        // WIRED MODE, FTDI
        set_onboard_led_color(led_chan, led_encoder, 255, 0, 0);//red
        gpio_set_level(GPIO_FT_EN, 1); // Enable ftdi 

        
    } else {
        // --- ACTION WHEN MODE IS LOW ---
        //Wireless, WIFI, yooooooooo
        set_onboard_led_color(led_chan, led_encoder, 0, 0, 255);//blue
        gpio_set_level(GPIO_FT_EN, 0); // ftdi into powersave
    }
}








/******************************************************************************
 *             
 *                                 SPI
 *                    
 ******************************************************************************/


/*
We are using the ESP32-S3's SPI2 peripheral in half-duplex mode to acquire data from the spectrometer.
 The SPI bus is configured to run in SCT mode, which allows for a series of transactions to be queued and
  executed in sequence. Each transaction consists of 16 bits of data.
*/



/*the number of samples to acquire in each burst from the spectrometer. This include the cycles of integration and 
the cycles of reading the 288 pixels. The ST pin is pulsed to trigger(control) the integration and reading phase.*/
uint16_t SAMPLES_PER_BURST = 289;

/*This is the offset of the valid data in each sample buffer.
So for example, if samples_per_burst =500, and we know that the the valid 288 samples start at index 100, we can set valid_data_offset to 100. */
uint16_t valid_data_offset = 1;

uint32_t increment_in_delay;

static bool set_valid_data_offset(uint16_t new_offset)
{
    if ((uint32_t)new_offset + SAMPLES_TO_SEND > SAMPLES_PER_BURST) {
        ESP_LOGW(TAG,
                 "Invalid offset %u: burst=%u, need=%u samples",
                 new_offset,
                 SAMPLES_PER_BURST,
                 SAMPLES_TO_SEND);
        return false;
    }

    valid_data_offset = new_offset;
    return true;
}

/*The time in us between two consecutive bursts from the spectrometer. Make sure it is more than the time required to complete the sct burst of SAMPLES_PER_BURST.*/
uint32_t DAQ_INTERVAL_US = 1000;

/*The maximum size of a single SPI transfer. This is not the size of data received but maximum the spi sct descriptors. 
The memory required to handle SAMPLES_PER_BURST sct transactions = SAMPLES_PER_BURST * sizeof(spi_multi_transaction_t).  Verify this once, not sure. */
uint32_t max_transfer_size = 4092 * 1500;

/*The frequency of spi clock. Max is 80MHz*/
uint32_t spiclk_hz = 60 * 1000 * 1000;


/*delay in us for which the ST pin is kept high to trigger the integration and reading phase of the spectrometer. It should be more than 38us for the spectrometer to work properly.*/
 uint32_t ST_delay_base = 8180;
uint32_t ST_delay=8180;

//there is 0.28 us extra delay every time the delay_ns is called
#define ST_predelay 5714 //ns

static spi_device_handle_t spi_handle;

static uint32_t *s_sample_buf_0 = NULL;
static uint32_t *s_sample_buf_1 = NULL;
static spi_multi_transaction_t *sct_segments_0 = NULL;
static spi_multi_transaction_t *sct_segments_1 = NULL;



/*this is changed by the timer isr*/
static volatile bool s_is_streaming = false;


/* sample frame structure which holds the acquired data. It is filled by sct and then submitted to the LCD driver(ftdi)/ wifi. */
typedef struct {
    uint32_t *samples;
    uint8_t buffer_id;
    uint32_t sequence;
} sample_frame_t;


static QueueHandle_t free_sample_queue;
static QueueHandle_t data_ready_queue;

static TaskHandle_t s_stream_task = NULL;
static TaskHandle_t s_command_task = NULL;

static SemaphoreHandle_t s_spi_idle_sem = NULL;

static esp_timer_handle_t daq_timer_handle = NULL;

static volatile uint32_t s_spi_frames_dropped;
static volatile uint32_t s_data_frames_dropped;



/*function to initialize the SPI hardware*/
static void init_spi_hardware(void)
{
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = GPIO_SPI_MOSI,
        .miso_io_num = GPIO_SPI_MISO,
        .sclk_io_num = GPIO_SPI_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .flags = SPICOMMON_BUSFLAG_IOMUX_PINS,
        .max_transfer_sz = max_transfer_size,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev_config = {
        .clock_source=SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = spiclk_hz,
        .mode = 0,
        .spics_io_num = GPIO_SPI_CS,
        .queue_size = 2,
        .flags = SPI_DEVICE_HALFDUPLEX,
        .dummy_bits = 0,
        .cs_ena_pretrans = 1,
        .cs_ena_posttrans = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev_config, &spi_handle));
    ESP_ERROR_CHECK(spi_bus_multi_trans_mode_enable(spi_handle, true));
}


/* 
Allocates and primes SPI buffers and multi-transaction segments based on the current burst size.
*/
static void reconfigure_burst_size(uint16_t new_size){


        if (sct_segments_0) {
        esp_err_t r0 = spi_device_release_multi_trans(spi_handle, sct_segments_0);
        if (r0 != ESP_OK && r0 != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "release sct_segments_0 failed: %d", r0);
        }
        }
        if (sct_segments_1) {
            esp_err_t r1 = spi_device_release_multi_trans(spi_handle, sct_segments_1);
            if (r1 != ESP_OK && r1 != ESP_ERR_INVALID_STATE) {
                ESP_LOGW(TAG, "release sct_segments_1 failed: %d", r1);
            }
        }

    // 1. Free existing dynamic allocations if already initialized
    if (s_sample_buf_0) heap_caps_free(s_sample_buf_0);
    if (s_sample_buf_1) heap_caps_free(s_sample_buf_1);
    if (sct_segments_0) free(sct_segments_0);
    if (sct_segments_1) free(sct_segments_1);

    // 2. Update tracking size
    uint32_t current_samples_per_burst = new_size;

    ESP_LOGI(TAG, "Free internal DMA heap: %u bytes",
         heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    // 3. Allocate new DMA-capable sample buffers
    s_sample_buf_0 = heap_caps_aligned_alloc(4,current_samples_per_burst * sizeof(uint32_t)*2 , MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);   // check  sizeof(uint32_t) *2
    s_sample_buf_1 = heap_caps_aligned_alloc(4,current_samples_per_burst * sizeof(uint32_t)*2 , MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);// check  sizeof(uint32_t) *2
    assert(s_sample_buf_0);
    assert(s_sample_buf_1);

    // 4. Allocate new multi-transaction segment arrays
ESP_LOGI(TAG, "Free internal DMA heap: %u bytes",
         heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    sct_segments_0 = (spi_multi_transaction_t *)heap_caps_malloc(current_samples_per_burst * sizeof(spi_multi_transaction_t),  MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    sct_segments_1 = (spi_multi_transaction_t *)heap_caps_malloc(current_samples_per_burst * sizeof(spi_multi_transaction_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    assert(sct_segments_0);
    assert(sct_segments_1);
ESP_LOGI(TAG, "Free internal DMA heap: %u bytes",
         heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    //5. Initialize each segment for both buffers
    for (int i = 0; i < current_samples_per_burst; i++) {
        memset(&sct_segments_0[i], 0, sizeof(spi_multi_transaction_t));
        sct_segments_0[i].base.rx_buffer = (uint8_t *)&s_sample_buf_0[i];
        sct_segments_0[i].base.rxlength = 16;
        sct_segments_0[i].base.length = 0;
        sct_segments_0[i].base.flags = 0;
        sct_segments_0[i].sct_gap_len = 0;

        memset(&sct_segments_1[i], 0, sizeof(spi_multi_transaction_t));
        sct_segments_1[i].base.rx_buffer = (uint8_t *)&s_sample_buf_1[i];
        sct_segments_1[i].base.rxlength = 16;
        sct_segments_1[i].base.length = 0;
        sct_segments_1[i].base.flags = 0;
        sct_segments_1[i].sct_gap_len = 0;
    }

   
ESP_LOGI(TAG, "Free internal DMA heap: %u bytes",
         heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    // 6. Prime the hardware pipeline
    spi_multi_transaction_t *ret_trans;
    ESP_LOGI(TAG, "Priming SCT SPI buffers for size: %u...", current_samples_per_burst);
    ESP_ERROR_CHECK(spi_device_queue_multi_trans(spi_handle,sct_segments_0,current_samples_per_burst,portMAX_DELAY));
    ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));
ESP_LOGI(TAG, "Free internal DMA heap: %u bytes",
         heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    ESP_ERROR_CHECK(spi_device_queue_multi_trans(spi_handle,sct_segments_1,current_samples_per_burst,portMAX_DELAY));
    ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));
ESP_LOGI(TAG, "Free internal DMA heap: %u bytes",
         heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    ESP_LOGI(TAG, "SCT SPI ready with dynamic sizing.");
}


static void IRAM_ATTR do_st_pulse(void) {
     ledc_timer_rst(LEDC_MODE, LEDC_TIMER);
            
     ledc_timer_resume(LEDC_MODE, LEDC_TIMER);
    delay_ns(ST_predelay);
    gpio_set_level(GPIO_ST_SIGNAL, 1);
    delay_ns(ST_delay);
    gpio_set_level(GPIO_ST_SIGNAL, 0);
    delay_ns(105300);
}


static void IRAM_ATTR spectrometer_stream_task(void *arg)
{
    spi_multi_transaction_t *ret_trans;
    uint32_t sequence = 0;
    static uint32_t s_heap_log_ctr = 0;

    while (1) {

        // if ((++s_heap_log_ctr % 500) == 0) {   // adjust N so it logs roughly every 1-2s at your fps
        //ESP_LOGI(TAG, "Free internal DMA heap: %u",(unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));}

        // Wait for DAQ timer
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        // Streaming disabled?
            if (!s_is_streaming) {
        xSemaphoreGive(s_spi_idle_sem);
        continue;
        }

        // Get a free ping-pong buffer
        uint8_t buffer_id;

        if (!xQueueReceive(free_sample_queue, &buffer_id, 0)) {
            
        s_spi_frames_dropped++; continue;}

        sample_frame_t frame = {.buffer_id = buffer_id,.sequence = sequence++};


       
        if (buffer_id == 0) {
                    // Resume the clock signal output
            // Force counter to zero so it always starts at phase 0

            
           do_st_pulse();
            ESP_ERROR_CHECK(spi_device_replay_multi_trans(spi_handle,sct_segments_0,portMAX_DELAY));
            ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));

                       // Freeze the clock signal output
             ledc_timer_pause(LEDC_MODE, LEDC_TIMER);
            frame.samples = s_sample_buf_0;

        } else {
            // Force counter to zero so it always starts at phase 0


            do_st_pulse();

             ESP_ERROR_CHECK(spi_device_replay_multi_trans(spi_handle,sct_segments_1,portMAX_DELAY));
            ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));
            
                // Freeze the clock signal output
             ledc_timer_pause(LEDC_MODE, LEDC_TIMER);
            frame.samples = s_sample_buf_1;
        }
        ledc_timer_rst(LEDC_MODE, LEDC_TIMER);
        // Hand completed frame to the active output task
        if (!xQueueSend(data_ready_queue, &frame, 0)) {
            s_data_frames_dropped++;

            // Buffer wasn't accepted, so immediately return it
            xQueueSend(free_sample_queue, &buffer_id, 0);
        
        }
        if (!s_is_streaming) {xSemaphoreGive(s_spi_idle_sem);}
        
}
}


    

static bool IRAM_ATTR execute_single_acquisition_wired(void)
{
    if (s_is_streaming) {
        ESP_LOGW(TAG, "Cannot execute single shot while streaming is active!");
        return false;
    }

    uint8_t buffer_id;
    if (!xQueueReceive(free_sample_queue, &buffer_id, pdMS_TO_TICKS(100))) {
        ESP_LOGE(TAG, "Single shot failed: buffer queue timeout");
       return false;
    }

    spi_multi_transaction_t *ret_trans;
    sample_frame_t frame = { .buffer_id = buffer_id, .sequence = 0 };

     if (buffer_id == 0) {
                    // Resume the clock signal output
            // Force counter to zero so it always starts at phase 0

            
           do_st_pulse();
            ESP_ERROR_CHECK(spi_device_replay_multi_trans(spi_handle,sct_segments_0,portMAX_DELAY));
            ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));

                       // Freeze the clock signal output
             ledc_timer_pause(LEDC_MODE, LEDC_TIMER);
            frame.samples = s_sample_buf_0;

        } else {
            // Force counter to zero so it always starts at phase 0


            do_st_pulse();

             ESP_ERROR_CHECK(spi_device_replay_multi_trans(spi_handle,sct_segments_1,portMAX_DELAY));
            ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));
            
                // Freeze the clock signal output
             ledc_timer_pause(LEDC_MODE, LEDC_TIMER);
            frame.samples = s_sample_buf_1;
        }
        ledc_timer_rst(LEDC_MODE, LEDC_TIMER);
        

    // Push directly to the LCD frame queue for one-time transmission
    if (xQueueSend(data_ready_queue, &frame, portMAX_DELAY) != pdTRUE) {
        xQueueSend(free_sample_queue, &buffer_id, 0);
    }
    
    ESP_LOGI(TAG, "Single-shot acquisition completed.");
    return true;
}





/**
 * ____________________________________________________________________
 *                      LCD_CAM/GDMA
 *_____________________________________________________________________
*/


/*
 * Keep this deeper than 2. At 2 kHz, 8 slots gives about 4 ms of buffering.
 */
#define LCD_DMA_SLOTS    8

/*
 * Use a non-zero GDMA channel so SPI_DMA_CH_AUTO is unlikely to collide with
 * LCD_CAM. If your ESP-IDF/target already uses CH3, move this to another free
 * TX channel.
 */
#define LCD_GDMA_CH      3
#define GDMA_PERIPH_LCD  5

/*
 *
 * 
 * fLCD_CLK = fLCD_CLK_S/(N+ b/a)
 * 
 * fLCD_CLK_S= 160MHz as clock source is PLL_F160M
 * fLCD_PCLK = f_LCD_CLK/MO
 * MO= LCD_CLKCNT_N+1
 */
#define LCD_CLKM_DIV_NUM 16
#define LCD_CLKM_DIV_A   1
#define LCD_CLKM_DIV_B   0
#define LCD_CLKCNT_N     1



/*
 * Frame:
 * 2-byte header + SAMPLES_TO_SEND 16-bit samples + 2-byte footer = 580 bytes. 
 */
#define LCD_FRAME_BYTES  (2 + (SAMPLES_TO_SEND * 2) + 2)


static dma_descriptor_t s_lcd_desc[LCD_DMA_SLOTS] __attribute__((aligned(16)));
static uint8_t *s_lcd_buf[LCD_DMA_SLOTS];



static void lcd_cam_init_hw(void)
{
    // 1. Enable Clocks (System Registry)
    REG_SET_BIT(SYSTEM_PERIP_CLK_EN1_REG, SYSTEM_LCD_CAM_CLK_EN | SYSTEM_DMA_CLK_EN);

    // 2. Release Resets
    REG_CLR_BIT(SYSTEM_PERIP_RST_EN1_REG, SYSTEM_LCD_CAM_RST | SYSTEM_DMA_RST);

    // 3. Configure Clock
    LCD_CAM.lcd_clock.lcd_clk_sel = 3;        // PLL_F160M
    LCD_CAM.lcd_clock.lcd_clkm_div_num = LCD_CLKM_DIV_NUM;  // Adjust to reach desired frequency
    LCD_CAM.lcd_clock.clk_en = 1;             // Force enable clock gate

    // 4. Configure User Settings
    LCD_CAM.lcd_user.lcd_dout = 1;
    LCD_CAM.lcd_user.lcd_always_out_en = 0;   // Enable continuous output
    LCD_CAM.lcd_user.lcd_dout_cyclelen = LCD_FRAME_BYTES-1; // Frame length - 1

    // CRITICAL: Update registers to commit the changes above
    LCD_CAM.lcd_user.lcd_update = 1;

    // 5. Reset internal FIFOs
    LCD_CAM.lcd_user.lcd_reset = 1;
    LCD_CAM.lcd_misc.lcd_afifo_reset = 1;
    esp_rom_delay_us(100);
}




static void configure_lcd_gpio(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << GPIO_AD0) | (1ULL << GPIO_AD1) |
                        (1ULL << GPIO_AD2) | (1ULL << GPIO_AD3) |
                        (1ULL << GPIO_AD4) | (1ULL << GPIO_AD5) |
                        (1ULL << GPIO_AD6) | (1ULL << GPIO_AD7) |
                        (1ULL << GPIO_LCD_WR),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    static const struct {
        int gpio;
        int sig;
    } data_map[] = {
        {GPIO_AD0, LCD_DATA_OUT0_IDX},
        {GPIO_AD1, LCD_DATA_OUT1_IDX},
        {GPIO_AD2, LCD_DATA_OUT2_IDX},
        {GPIO_AD3, LCD_DATA_OUT3_IDX},
        {GPIO_AD4, LCD_DATA_OUT4_IDX},
        {GPIO_AD5, LCD_DATA_OUT5_IDX},
        {GPIO_AD6, LCD_DATA_OUT6_IDX},
        {GPIO_AD7, LCD_DATA_OUT7_IDX},
    };

    
    for (int i = 0; i < 8; i++) {esp_rom_gpio_connect_out_signal(data_map[i].gpio,data_map[i].sig,false,false);}

    /*
     * FT2232H async FIFO WR# is active low. The standalone LCD test inverted
     * LCD_PCLK, so keep that behavior here.
     */
    esp_rom_gpio_connect_out_signal(GPIO_LCD_WR, LCD_PCLK_IDX, true, false);
}

static inline void cache_writeback_region(void *addr, size_t size)
{
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    esp_cache_msync(addr, size, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#else
    (void)addr;
    (void)size;
#endif
}

static void fill_idle_lcd_frame(uint8_t *dst)
{
    dst[0] = 0xAA;
    dst[1] = 0x55;
    memset(&dst[2], 0, SAMPLES_TO_SEND * 2);
    dst[2 + SAMPLES_TO_SEND * 2] = 0xFF;
    dst[2 + SAMPLES_TO_SEND * 2 + 1] = 0xFF;
}

static void lcd_dma_ring_init(void)
{
    for (uint32_t i = 0; i < LCD_DMA_SLOTS; i++) {
        s_lcd_buf[i] = heap_caps_aligned_alloc(4,LCD_FRAME_BYTES,MALLOC_CAP_DMA |MALLOC_CAP_INTERNAL |MALLOC_CAP_8BIT);
        assert(s_lcd_buf[i]);

        fill_idle_lcd_frame(s_lcd_buf[i]);
        cache_writeback_region(s_lcd_buf[i], LCD_FRAME_BYTES);

        memset(&s_lcd_desc[i], 0, sizeof(s_lcd_desc[i]));
        s_lcd_desc[i].dw0.size = LCD_FRAME_BYTES;
        s_lcd_desc[i].dw0.length = LCD_FRAME_BYTES;
        s_lcd_desc[i].dw0.suc_eof = 1;
        s_lcd_desc[i].dw0.owner = 1;
        s_lcd_desc[i].buffer = s_lcd_buf[i];
        s_lcd_desc[i].next = &s_lcd_desc[(i + 1) % LCD_DMA_SLOTS];
    }

    cache_writeback_region(s_lcd_desc, sizeof(s_lcd_desc));
    ESP_LOGI(TAG, "LCD DMA ring ready: %u slots x %u bytes",LCD_DMA_SLOTS, LCD_FRAME_BYTES);
}




static void lcd_cam_gdma_start(void)
{
    REG_SET_BIT(SYSTEM_PERIP_CLK_EN1_REG, SYSTEM_LCD_CAM_CLK_EN);
    REG_CLR_BIT(SYSTEM_PERIP_RST_EN1_REG, SYSTEM_LCD_CAM_RST);
    REG_SET_BIT(SYSTEM_PERIP_CLK_EN1_REG, SYSTEM_DMA_CLK_EN);
    REG_CLR_BIT(SYSTEM_PERIP_RST_EN1_REG, SYSTEM_DMA_RST);

    LCD_CAM.lcd_clock.val = 0;
    LCD_CAM.lcd_clock.lcd_clk_sel = 3;
    LCD_CAM.lcd_clock.lcd_clkm_div_num = LCD_CLKM_DIV_NUM;
    LCD_CAM.lcd_clock.lcd_clkm_div_a = LCD_CLKM_DIV_A;
    LCD_CAM.lcd_clock.lcd_clkm_div_b = LCD_CLKM_DIV_B;
    LCD_CAM.lcd_clock.lcd_clkcnt_n = LCD_CLKCNT_N;
    LCD_CAM.lcd_clock.lcd_clk_equ_sysclk = 0;
    LCD_CAM.lcd_clock.lcd_ck_idle_edge = 0;
    LCD_CAM.lcd_clock.lcd_ck_out_edge = 0;
    LCD_CAM.lcd_clock.clk_en = 1;

    LCD_CAM.lcd_ctrl.lcd_rgb_mode_en = 0;

    LCD_CAM.lcd_user.val = 0;
    LCD_CAM.lcd_user.lcd_2byte_en = 0;
    LCD_CAM.lcd_user.lcd_cmd = 0;
    LCD_CAM.lcd_user.lcd_dummy = 0;
    LCD_CAM.lcd_user.lcd_dout = 1;
    LCD_CAM.lcd_user.lcd_always_out_en = 0;
    LCD_CAM.lcd_user.lcd_dout_cyclelen = LCD_FRAME_BYTES - 1;
    LCD_CAM.lcd_user.lcd_bit_order = 0;
    LCD_CAM.lcd_user.lcd_8bits_order = 0;

    LCD_CAM.lcd_misc.val = 0;
    LCD_CAM.lcd_misc.lcd_cd_idle_edge = 0;
    LCD_CAM.lcd_misc.lcd_cd_cmd_set = 0;
    LCD_CAM.lcd_misc.lcd_cd_data_set = 0;

    LCD_CAM.lcd_user.lcd_update = 1;
    LCD_CAM.lcd_user.lcd_reset = 1;
    LCD_CAM.lcd_misc.lcd_afifo_reset = 1;
    esp_rom_delay_us(1);

    GDMA.channel[LCD_GDMA_CH].out.conf0.out_rst = 1;
    GDMA.channel[LCD_GDMA_CH].out.conf0.out_rst = 0;

    GDMA.channel[LCD_GDMA_CH].out.peri_sel.sel = GDMA_PERIPH_LCD;
    GDMA.channel[LCD_GDMA_CH].out.conf0.out_data_burst_en = 1;
    GDMA.channel[LCD_GDMA_CH].out.conf0.outdscr_burst_en = 1;
    GDMA.channel[LCD_GDMA_CH].out.conf0.out_eof_mode = 1;
    GDMA.channel[LCD_GDMA_CH].out.conf0.out_auto_wrback = 0;

    GDMA.channel[LCD_GDMA_CH].out.int_ena.val = 0;
    GDMA.channel[LCD_GDMA_CH].out.int_clr.val = 0xFFFFFFFFUL;

    /*
     * ESP32-S3 GDMA out_link.addr stores the low 20 bits of the descriptor
     * address. Do not shift this right by 12.
     */
    GDMA.channel[LCD_GDMA_CH].out.link.addr =
        ((uint32_t)&s_lcd_desc[0]) & 0xFFFFF;

    GDMA.channel[LCD_GDMA_CH].out.link.start = 1;

    esp_rom_delay_us(4);

    LCD_CAM.lcd_user.lcd_update = 1;
    LCD_CAM.lcd_user.lcd_start = 1;

    ESP_LOGI(TAG, "LCD_CAM started: GDMA CH%u, WR# GPIO%d, frame=%u bytes",LCD_GDMA_CH, GPIO_LCD_WR, LCD_FRAME_BYTES);
    ESP_LOGI(TAG, "GDMA status: park=%u dscr=0x%05lx int=0x%08lx fifo=0x%08lx",GDMA.channel[LCD_GDMA_CH].out.link.park,
             (unsigned long)GDMA.channel[LCD_GDMA_CH].out.state.dscr_addr,
             (unsigned long)GDMA.channel[LCD_GDMA_CH].out.int_st.val,
             (unsigned long)GDMA.channel[LCD_GDMA_CH].out.outfifo_status.val);
}

static void pack_spi_samples_to_lcd_frame(uint8_t *dst, const uint32_t *src)
{
    dst[0] = 0xAA;
    dst[1] = 0x55;

    // Advance past the skipped samples (2 bytes per sample)
    const uint8_t *byte_src = (const uint8_t *)src + (valid_data_offset * 2);

    int pixel_idx = 0;
    for (int i = 0; i < SAMPLES_TO_SEND / 2; i++) { // Two 16-bit samples = 4 consecutive bytes.
        const uint8_t *raw = byte_src + (i * 4);

        dst[2 + i * 4 + 0] = raw[0];
        dst[2 + i * 4 + 1] = raw[1];

        dst[2 + i * 4 + 2] = raw[2];
        dst[2 + i * 4 + 3] = raw[3];
    }


    dst[2 + SAMPLES_TO_SEND * 2] = 0xFF;
    dst[2 + SAMPLES_TO_SEND * 2 + 1] = 0xFF;
}

static void lcd_transmit_task(void *arg)
{
    sample_frame_t frame;
    uint32_t slot = 0;

    while (1) {
        if (xQueueReceive(data_ready_queue, &frame, portMAX_DELAY)) {
            // 1. Pack data into the specific DMA buffer
            pack_spi_samples_to_lcd_frame(s_lcd_buf[slot], frame.samples);

            // 2. Prepare descriptor (owner=1 tells DMA it's ready to send)
            s_lcd_desc[slot].dw0.owner = 1;
            cache_writeback_region(s_lcd_buf[slot], LCD_FRAME_BYTES);
            cache_writeback_region(&s_lcd_desc[slot], sizeof(s_lcd_desc[slot]));

            // 3. Point GDMA to this specific descriptor
            GDMA.channel[LCD_GDMA_CH].out.link.addr = ((uint32_t)&s_lcd_desc[slot]) & 0xFFFFF;

            // 4. Trigger the burst (I8080 One-Shot)
            LCD_CAM.lcd_user.lcd_update = 1; // Commit register changes
            LCD_CAM.lcd_user.lcd_start = 1;  // Execute the burst

            // 5. Cleanup
            xQueueSend(free_sample_queue, &frame.buffer_id, portMAX_DELAY);
            slot = (slot + 1) % LCD_DMA_SLOTS;

            // Yield to prevent watchdog triggers
            taskYIELD();
        }
    }
}




/**
 * _______________________________________________________________________
 *                 COMMAND/ CONTROL TASKS
 * ________________________________________________________________________
 */


static void stop_streaming(void)
{
    if (!s_is_streaming) {
        return;
    }

    /*
     * Remove any stale acknowledgement.
     */
    while (xSemaphoreTake(s_spi_idle_sem, 0) == pdTRUE) {
    }

    s_is_streaming = false;

    ESP_ERROR_CHECK(
        esp_timer_stop(daq_timer_handle)
    );

    /*
     * Wake SPI task if it is waiting.
     */
    xTaskNotifyGive(s_stream_task);

    /*
     * Wait until current acquisition, if any, is completely finished.
     */
    xSemaphoreTake(s_spi_idle_sem, portMAX_DELAY);
     //ESP_LOGI(TAG, "Free internal DMA heap after stop: %u",  (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));

}




static bool settings_allowed(void)
{
    return !s_is_streaming;
}


/**
* ______________________________________________________________________
*                   UART 
* ______________________________________________________________________
*/


#define UART_PORT_NUM UART_NUM_1  // Changed from UART_NUM_0 coz its difficult 

// Initialize UART for control commands 
void init_control_uart(void) {
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_PORT_NUM, &uart_config);
    uart_set_pin(UART_PORT_NUM, GPIO_UART_TX, GPIO_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_PORT_NUM, 256, 0, 0, NULL, 0);
}

// Task to handle UART commands for starting/stopping streaming

static void uart_control_task(void *arg)
{
    uint8_t data[64];
    while (1) {
        //ESP_LOGI(TAG, "still in loop");
        //ESP_LOGI(TAG, "DEBUG: Waiting to read UART bytes...");
        int len = uart_read_bytes(UART_PORT_NUM,data,sizeof(data) - 1,pdMS_TO_TICKS(100));
        //ESP_LOGI(TAG, "DEBUG: uart_read_bytes completed, len = %d", len);
        if (len > 0) {
            data[len] = '\0';


            ESP_LOGI(TAG, "something received");
           ESP_LOGI(TAG, "Received %d bytes: %.*s", len, len, (char *)data);
            /* ----------------------------------------------------------
             * START
             * ---------------------------------------------------------- */
            

            if (strstr((char *)data, "START")) 
                {
                    
                    if (s_is_streaming) {
                    uart_write_bytes(UART_PORT_NUM,"STATUS: ALREADY_RUNNING\n",24);
                    continue;
                    }
                ESP_ERROR_CHECK(esp_timer_start_periodic(daq_timer_handle,DAQ_INTERVAL_US));    
                s_is_streaming = true;
               
                ESP_LOGI(TAG, "Streaming started");
                uart_write_bytes(UART_PORT_NUM,"STATUS: STARTED\n",16);
            }

            /* ----------------------------------------------------------
             * STOP
             * ---------------------------------------------------------- */
            else if (strstr((char *)data, "STOP")) {
                ESP_LOGI(TAG, "STOP command received");
                if (!s_is_streaming) {
                    uart_write_bytes(UART_PORT_NUM,"STATUS: ALREADY_STOPPED\n",24);
                    continue;
                }

                /*
                 * stop_streaming():
                 *   - disables streaming
                 *   - stops timer
                 *   - wakes SPI task
                 *   - waits until SPI is completely idle
                 */
                stop_streaming();
                ESP_LOGI(TAG, "Streaming stopped");
                uart_write_bytes(UART_PORT_NUM,"STATUS: STOPPED\n",16);
            }


            /* ----------------------------------------------------------
             * SINGLE
             *
             * SINGLE is allowed while streaming, but first performs
             * a proper STOP and waits until SPI is completely idle.
             * ---------------------------------------------------------- */
            else if (strstr((char *)data, "SINGLE")) {
                if (s_is_streaming) {
                    stop_streaming();
                }

                if (execute_single_acquisition_wired()) {uart_write_bytes(UART_PORT_NUM,"STATUS: SINGLE_DONE\n", 20 );}
                else {uart_write_bytes( UART_PORT_NUM, "ERROR: SINGLE_FAILED\n", 21 );}
            }

            
            /* ----------------------------------------------------------
             * BURST=<number>
             *
             * Burst size can ONLY be changed while stopped.
             * ---------------------------------------------------------- */
           /*
            else if (strncmp((char *)data, "BURST=", 6) == 0) {
                if (s_is_streaming) {
                    uart_write_bytes(UART_PORT_NUM,"ERROR: STOP_REQUIRED\n",21);
                    continue;
                     }
                uint32_t requested_burst =strtoul((char *)data + 6, NULL, 10);

                if (requested_burst > 0 && requested_burst <= 1000) {
                    
                    reconfigure_burst_size((uint16_t)requested_burst);

                    
                    SAMPLES_PER_BURST =(uint16_t)requested_burst;

                    uart_write_bytes(UART_PORT_NUM,"STATUS: BURST_UPDATED\n", 22);

                    ESP_LOGI(TAG,"Burst size updated: %u",SAMPLES_PER_BURST);
                }
                else {
                    uart_write_bytes(UART_PORT_NUM,"ERROR: INVALID_BURST\n",21);
                }
            }
            */
            /* ----------------------------------------------------------
             * OFFSET=<number>
             *
             * Offset can ONLY be changed while stopped.
             * ---------------------------------------------------------- */
            /*
            else if (strncmp((char *)data, "OFFSET=", 7) == 0) {
                if (s_is_streaming) {
                    uart_write_bytes(UART_PORT_NUM,"ERROR: STOP_REQUIRED\n", 21);
                    continue;
                }

                uint32_t requested_offset = strtoul((char *)data + 7, NULL, 10);

                if (requested_offset <= UINT16_MAX && set_valid_data_offset((uint16_t)requested_offset)) {
                    uart_write_bytes(UART_PORT_NUM, "STATUS: OFFSET_UPDATED\n", 23);
                    ESP_LOGI(TAG,"Valid data offset updated: %u",valid_data_offset);
                }
                else {
                    uart_write_bytes(UART_PORT_NUM, "ERROR: INVALID_OFFSET\n",22);
                }
            }
            
            */
            /* ----------------------------------------------------------
             * INTERVAL=<microseconds>
             *
             * Interval can ONLY be changed while stopped.
             *
             * IMPORTANT:
             * Do NOT restart the timer here.
             * The new interval will be used on the next START.
             * ---------------------------------------------------------- */
            else if (strncmp((char *)data, "INTERVAL=", 9) == 0) {
                if (s_is_streaming) {
                    uart_write_bytes(UART_PORT_NUM,"ERROR: STOP_REQUIRED\n", 21);
                    continue;
                }

                uint32_t new_interval =   strtoul((char *)data + 9, NULL, 10);

                if (new_interval >= 100 && new_interval <= UINT32_MAX) {
                    DAQ_INTERVAL_US = (uint32_t)new_interval;
                    uart_write_bytes( UART_PORT_NUM, "STATUS: INTERVAL_UPDATED\n", 25);

                    ESP_LOGI( TAG, "DAQ interval updated: %u us",  DAQ_INTERVAL_US );
                }
                else {
                    uart_write_bytes( UART_PORT_NUM, "ERROR: INVALID_INTERVAL\n", 24);
                }
            }


            /* ----------------------------------------------------------
             * DELAY=<microseconds>
             *
             * Delay can ONLY be changed while stopped.
             * ---------------------------------------------------------- */
            else if (strncmp((char *)data, "DELAY=", 6) == 0) {
                if (s_is_streaming) {
                    uart_write_bytes( UART_PORT_NUM, "ERROR: STOP_REQUIRED\n", 21);
                    continue;
                }

                uint32_t new_delay = strtoul((char *)data + 6, NULL, 10);

                if (new_delay >= 6) { increment_in_delay = (new_delay-6);
                    ST_delay=ST_delay_base+increment_in_delay*1000*1.4;
                    uart_write_bytes( UART_PORT_NUM, "STATUS: DELAY_UPDATED\n", 22);

                    ESP_LOGI( TAG,"ST delay updated: %lu us", (unsigned long)ST_delay);
                }
                else {
                    uart_write_bytes( UART_PORT_NUM, "ERROR: INVALID_DELAY\n",21 );
                }
            }

            /* ----------------------------------------------------------
             * LED=<3-bit mask>  (e.g., LED=000, LED=101, LED=111)
             *
             * Bit order: [UVA][WHITE][NIR]
             * ---------------------------------------------------------- */
            else if (strncmp((char *)data, "LEDS=", 5) == 0) {
                char *mask = (char *)data + 5;

                if (strlen(mask) >= 3 && 
                   (mask[0] == '0' || mask[0] == '1') &&
                   (mask[1] == '0' || mask[1] == '1') &&
                   (mask[2] == '0' || mask[2] == '1')) {

                    gpio_set_level(GPIO_LED_UVA,   mask[0] - '0');
                    gpio_set_level(GPIO_LED_WHITE, mask[1] - '0');
                    gpio_set_level(GPIO_LED_NIR,   mask[2] - '0');

                    uart_write_bytes(UART_PORT_NUM, "STATUS: LEDS_UPDATED\n", 20);
                    ESP_LOGI(TAG, "LED States Updated -> UVA: %c, White: %c, NIR: %c",
                             mask[0], mask[1], mask[2]);
                } else {
                    uart_write_bytes(UART_PORT_NUM, "ERROR: INVALID_LED_MASK\n", 24);
                }
            }

        }

        /*
         * Small delay so the command task does not continuously
         * consume CPU while there are no commands.
         */
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}





/* -------------------------------------------------------------------------- */
/*                         WIRELESS MODE (WIFI / UDP)                         */
/* -------------------------------------------------------------------------- */

static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data) 
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        ESP_LOGW(TAG, "Station disconnected, clearing PC connection target.");
        is_pc_connected = false;
    }
}


static void wifi_init_softap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.dynamic_tx_buf_num = 16;  
    cfg.dynamic_rx_buf_num = 16;
    cfg.wifi_task_core_id = 0;   
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .beacon_interval = 100,
            .ssid = WIFI_SSID,
            .ssid_len = strlen(WIFI_SSID),
            .channel = 1,          
            .password = WIFI_PASS,
            .max_connection = 4, 
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = {
                .capable = false,
                .required = false
            }
            

        },
        
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    
    ESP_ERROR_CHECK(esp_wifi_disable_pmf_config(WIFI_IF_AP));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20));

    // Prevent Wi-Fi radio from sleeping during idle times
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_inactive_time(WIFI_IF_AP, 300);
        // In wifi_init_softap():
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
}






static void udp_data_task(void *arg) {
    sample_frame_t frame;
    static uint8_t udp_frame_buf[4 + (SAMPLES_TO_SEND * 2) + 2]; 

    udp_frame_buf[0] = 0xAA; udp_frame_buf[1] = 0x55;
    udp_frame_buf[2] = (SAMPLES_TO_SEND >> 8) & 0xFF;
    udp_frame_buf[3] = SAMPLES_TO_SEND & 0xFF;
    int footer_idx = 4 + (SAMPLES_TO_SEND * 2);
    udp_frame_buf[footer_idx] = 0xFF; udp_frame_buf[footer_idx + 1] = 0xFF;

    while(1) {
        if (xQueueReceive(data_ready_queue, &frame, portMAX_DELAY)) {
            if (!is_pc_connected || udp_sock < 0) {
                xQueueSend(free_sample_queue, &frame.buffer_id, 0);
                continue;
            }

            const uint8_t *byte_src =
            (const uint8_t *)frame.samples + (valid_data_offset * 2);

            for (int i = 0; i < SAMPLES_TO_SEND / 2; i++) {

                const uint8_t *raw = byte_src + (i * 4);

                udp_frame_buf[4 + i * 4 + 0] = raw[0];
                udp_frame_buf[4 + i * 4 + 1] = raw[1];

                udp_frame_buf[4 + i * 4 + 2] = raw[2];
                udp_frame_buf[4 + i * 4 + 3] = raw[3];
            }
            sendto(udp_sock, udp_frame_buf, sizeof(udp_frame_buf), MSG_DONTWAIT, 
                   (struct sockaddr *)&pc_target_addr, sizeof(pc_target_addr));
                   
            xQueueSend(free_sample_queue, &frame.buffer_id, portMAX_DELAY);
        }
    }
}


static void IRAM_ATTR execute_single_acquisition_wireless(void)
{
    if (s_is_streaming) {
        ESP_LOGW(TAG, "Cannot execute single shot while streaming is active!");
        return;
    }

    uint8_t buffer_id;
    if (!xQueueReceive(free_sample_queue, &buffer_id, pdMS_TO_TICKS(100))) {
        ESP_LOGE(TAG, "Single shot failed: buffer queue timeout");
        return;
    }

    spi_multi_transaction_t *ret_trans;
    sample_frame_t frame = { .buffer_id = buffer_id, .sequence = 0 };

    if (buffer_id == 0) {
                    // Resume the clock signal output
            // Force counter to zero so it always starts at phase 0

            
           do_st_pulse();
            ESP_ERROR_CHECK(spi_device_replay_multi_trans(spi_handle,sct_segments_0,portMAX_DELAY));
            ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));

                       // Freeze the clock signal output
             ledc_timer_pause(LEDC_MODE, LEDC_TIMER);
            frame.samples = s_sample_buf_0;

        } else {
            // Force counter to zero so it always starts at phase 0


            do_st_pulse();

             ESP_ERROR_CHECK(spi_device_replay_multi_trans(spi_handle,sct_segments_1,portMAX_DELAY));
            ESP_ERROR_CHECK(spi_device_get_multi_trans_result(spi_handle,&ret_trans,portMAX_DELAY));
            
                // Freeze the clock signal output
             ledc_timer_pause(LEDC_MODE, LEDC_TIMER);
            frame.samples = s_sample_buf_1;
        }
        ledc_timer_rst(LEDC_MODE, LEDC_TIMER);
        

    if (xQueueSend(data_ready_queue, &frame, portMAX_DELAY) != pdTRUE) {
        xQueueSend(free_sample_queue, &buffer_id, 0);
    }
    
    ESP_LOGI(TAG, "Wireless single-shot acquisition completed.");
}



static void udp_command_task(void *arg)
{
    /* --------------------------------------------------------------
     * Create UDP socket
     * -------------------------------------------------------------- */
    udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

    if (udp_sock < 0) {
        ESP_LOGE(TAG, "Failed to create UDP socket");
        vTaskDelete(NULL);
        return;
    }
    /* Increase send buffer for streaming data */
    int sndbuf = 512 * 1024;
    setsockopt( udp_sock, SOL_SOCKET,SO_SNDBUF,  &sndbuf,sizeof(sndbuf));

    /* Non-blocking socket */
    int flags = fcntl( udp_sock, F_GETFL, 0);

    fcntl( udp_sock, F_SETFL,flags | O_NONBLOCK);

    /* --------------------------------------------------------------
     * UDP server address
     * -------------------------------------------------------------- */
    struct sockaddr_in server_addr = {.sin_family = AF_INET,.sin_port = htons(UDP_PORT),.sin_addr.s_addr = htonl(INADDR_ANY)};

    if (bind( udp_sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "UDP bind failed");
        close(udp_sock);
        udp_sock = -1;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI( TAG,"UDP command server listening on port %d",UDP_PORT);

    /* --------------------------------------------------------------
     * Command buffer
     * -------------------------------------------------------------- */
    uint8_t data[64];
    struct sockaddr_in source_addr;
    socklen_t addr_len;
    while (1) {
        addr_len = sizeof(source_addr);
        int len = recvfrom(udp_sock,data,sizeof(data) - 1,0,(struct sockaddr *)&source_addr, &addr_len);
        if (len > 0) {
            /*
             * Remember the most recent PC that sent a command.
             * udp_data_task() uses this address for sample data.
             */
            pc_target_addr = source_addr;
            is_pc_connected = true;
            data[len] = '\0';
            ESP_LOGI( TAG,"UDP command: %s",(char *)data );


            /* ------------------------------------------------------
             * START
             *
             * Supports:
             *     START
             *     c
             * ------------------------------------------------------ */
            if ( (len == 1 && data[0] == 'c') || strstr((char *)data, "START")) {
                if (s_is_streaming) {
                    sendto(udp_sock, "STATUS: ALREADY_RUNNING\n", 24, 0, (struct sockaddr *)&source_addr, addr_len);
                    continue;
                }   
                ESP_ERROR_CHECK(esp_timer_start_periodic( daq_timer_handle, DAQ_INTERVAL_US ) );
                s_is_streaming = true;

                ESP_LOGI( TAG, "Streaming started");

                sendto( udp_sock,"STATUS: STARTED\n",16, 0,(struct sockaddr *)&source_addr, addr_len);
            }

            /* ------------------------------------------------------
             * STOP
             *
             * Supports:
             *     STOP
             *     s
             * ------------------------------------------------------ */
            else if ((len == 1 && data[0] == 's') ||strstr((char *)data, "STOP")) {
                if (!s_is_streaming) {
                    sendto(udp_sock, "STATUS: ALREADY_STOPPED\n", 24, 0,(struct sockaddr *)&source_addr, addr_len);
                    continue;
                }
                /*
                 * This performs a proper synchronized stop.
                 */
                stop_streaming();

                ESP_LOGI(TAG, "Streaming stopped");

                sendto( udp_sock,"STATUS: STOPPED\n", 16, 0,(struct sockaddr *)&source_addr, addr_len );
            }
            /* ------------------------------------------------------
             * SINGLE
             *
             * If streaming is active:
             *
             *     STOP
             *       ↓
             *     wait for SPI idle
             *       ↓
             *     SINGLE
             *
             * ------------------------------------------------------ */
            else if (
                strstr((char *)data, "SINGLE")
            ) { if (s_is_streaming) {
                    stop_streaming();
                }
                execute_single_acquisition_wireless();
                sendto( udp_sock,"STATUS: SINGLE_DONE\n", 20, 0, (struct sockaddr *)&source_addr, addr_len );
            }


            /* ------------------------------------------------------
             * BURST=<number>
             *
             * Only allowed while stopped.
             * ------------------------------------------------------ */
            /*
            else if (strncmp((char *)data, "BURST=", 6) == 0) {
                if (s_is_streaming) {
                    sendto( udp_sock, "ERROR: STOP_REQUIRED\n",21, 0, (struct sockaddr *)&source_addr, addr_len );
                    continue;
                }

                uint32_t requested_burst =strtoul( (char *)data + 6, NULL, 10 );

                if ( requested_burst > 0 && requested_burst <= 1000) {
                   
                    reconfigure_burst_size((uint16_t)requested_burst );
                    SAMPLES_PER_BURST =(uint16_t)requested_burst;

                    sendto( udp_sock, "STATUS: BURST_UPDATED\n", 22,  0, (struct sockaddr *)&source_addr,addr_len);

                    ESP_LOGI(TAG, "Burst size updated: %u",  SAMPLES_PER_BURST);
                }
                else { 
                    sendto( udp_sock,  "ERROR: INVALID_BURST\n", 21, 0, (struct sockaddr *)&source_addr, addr_len );
                }
            }*/


            /* ------------------------------------------------------
             * OFFSET=<number>
             *
             * Only allowed while stopped.
             * ------------------------------------------------------ */
            /*else if ( strncmp((char *)data, "OFFSET=", 7) == 0 ) {
                if (s_is_streaming) { 
                    sendto( udp_sock, "ERROR: STOP_REQUIRED\n", 21,0,  (struct sockaddr *)&source_addr, addr_len );
                    continue;
                }

                uint32_t requested_offset = strtoul( (char *)data + 7,NULL,  10 );

                if (  requested_offset <= UINT16_MAX && set_valid_data_offset( (uint16_t)requested_offset) ) {
                    sendto( udp_sock, "STATUS: OFFSET_UPDATED\n", 23, 0, (struct sockaddr *)&source_addr, addr_len );
                    ESP_LOGI( TAG, "Valid data offset updated: %u",valid_data_offset);
                }
                else {
                    sendto( udp_sock, "ERROR: INVALID_OFFSET\n",22, 0,(struct sockaddr *)&source_addr,addr_len );
                }
            }*/

            /* ------------------------------------------------------
             * INTERVAL=<microseconds>
             *
             * Only allowed while stopped.
             *
             * IMPORTANT:
             * Timer is NOT restarted here.
             * ------------------------------------------------------ */
            else if ( strncmp((char *)data, "INTERVAL=", 9) == 0 ) {
                if (s_is_streaming) {
                    sendto( udp_sock,"ERROR: STOP_REQUIRED\n", 21, 0,(struct sockaddr *)&source_addr, addr_len);
                    continue;
                }

                uint32_t new_interval =strtoul( (char *)data + 9,NULL, 10);
                if ( new_interval >= 100 &&  new_interval <= UINT32_MAX ) {

                    DAQ_INTERVAL_US = (uint32_t)new_interval;
                    sendto( udp_sock, "STATUS: INTERVAL_UPDATED\n", 25, 0,(struct sockaddr *)&source_addr,  addr_len );
                    ESP_LOGI(  TAG, "DAQ interval updated: %u us",  DAQ_INTERVAL_US );
                }
                else {
                    sendto(  udp_sock, "ERROR: INVALID_INTERVAL\n", 24,  0,  (struct sockaddr *)&source_addr, addr_len   );
                }
            }

            /* ------------------------------------------------------
             * DELAY=<microseconds>
             *
             * Only allowed while stopped.
             * ------------------------------------------------------ */
            else if (
                strncmp((char *)data, "DELAY=", 6) == 0
            ) {
                if (s_is_streaming) {
                    sendto( udp_sock,"ERROR: STOP_REQUIRED\n",21, 0,   (struct sockaddr *)&source_addr, addr_len );
                    continue;
                }

                uint32_t new_delay = strtoul( (char *)data + 6,   NULL,  10  );

                if (new_delay >= 6) { increment_in_delay = (new_delay-6);
                    ST_delay=ST_delay_base+increment_in_delay*1000*1.4;
                    sendto(  udp_sock, "STATUS: DELAY_UPDATED\n",22,   0,  (struct sockaddr *)&source_addr,    addr_len);

                    ESP_LOGI(TAG,  "ST delay updated: %lu us", (unsigned long)ST_delay  );
                }
                else {
                    sendto( udp_sock, "ERROR: INVALID_DELAY\n", 21, 0, (struct sockaddr *)&source_addr,  addr_len );
                }
            }

            /* ------------------------------------------------------
             * LED=<3-bit mask>  (e.g., LED=000, LED=101, LED=111)
             *
             * Bit order: [UVA][WHITE][NIR]
             * ------------------------------------------------------ */
            else if (strncmp((char *)data, "LEDS=", 5) == 0) {
                char *mask = (char *)data + 5;

                if (strlen(mask) >= 3 && 
                   (mask[0] == '0' || mask[0] == '1') &&
                   (mask[1] == '0' || mask[1] == '1') &&
                   (mask[2] == '0' || mask[2] == '1')) {

                    gpio_set_level(GPIO_LED_UVA,   mask[0] - '0');
                    gpio_set_level(GPIO_LED_WHITE, mask[1] - '0');
                    gpio_set_level(GPIO_LED_NIR,   mask[2] - '0');

                    sendto(udp_sock, "STATUS: LEDS_UPDATED\n", 20, 0, 
                           (struct sockaddr *)&source_addr, addr_len);
                    ESP_LOGI(TAG, "LEDS States Updated -> UVA: %c, White: %c, NIR: %c",
                             mask[0], mask[1], mask[2]);
                } else {
                    sendto(udp_sock, "ERROR: INVALID_LED_MASK\n", 24, 0, 
                           (struct sockaddr *)&source_addr, addr_len);
                }
            }

            /* ------------------------------------------------------
             * UNKNOWN COMMAND
             * ------------------------------------------------------ */
            else {
                sendto( udp_sock, "ERROR: UNKNOWN_COMMAND\n",   23, 0, (struct sockaddr *)&source_addr,  addr_len );
            }
        }
         else {
             vTaskDelay(pdMS_TO_TICKS(2));   // yield when there's nothing to do
              }   
        /*
         * Socket is non-blocking, so yield when there is no
         * command instead of spinning continuously.
         */
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}




            


/**
* _______________________________________________________________________
*                         TIMER SETUP
* _______________________________________________________________________
*/


/*ISR which triggers the spectrometer streaming.*/
static void IRAM_ATTR daq_timer_callback(void *arg)
{
    (void)arg;

    BaseType_t hp_task_woken = pdFALSE;
    TaskHandle_t task = s_stream_task;

    if (task != NULL) {
        vTaskNotifyGiveFromISR(task, &hp_task_woken);
        if (hp_task_woken) {
            portYIELD_FROM_ISR();
        }
    }
}

static void setup_timer(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback = daq_timer_callback,
        .name = "daq_sct_timer",
        .dispatch_method = ESP_TIMER_ISR
    };

    ESP_ERROR_CHECK(
        esp_timer_create(&timer_args, &daq_timer_handle)
    );
}


/* Task to allocate SPI DMA interrupts and SCT descriptors on Core 1 */
static void spi_init_task(void *arg)
{
    TaskHandle_t caller_task = (TaskHandle_t)arg;

    // Running on Core 1, so interrupt allocation inside esp_intr_alloc attaches to Core 1
    init_spi_hardware();
    reconfigure_burst_size(SAMPLES_PER_BURST);

    // Signal back to app_main that initialization is complete
    xTaskNotifyGive(caller_task);
    vTaskDelete(NULL);
}

/* Helper function to trigger Core 1 SPI initialization and block until done */
static void init_spi_on_core1(void)
{
    TaskHandle_t caller = xTaskGetCurrentTaskHandle();
    xTaskCreatePinnedToCore(spi_init_task, "spi_init_task", 4096, (void *)caller, 5, NULL, 1);
    
    // Wait until spi_init_task completes
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}

void app_main(void)
{   
    // Initialize

    init_ledc_clock();
    // Freeze the clock signal output
    ledc_timer_pause(LEDC_MODE, LEDC_TIMER);
    configure_onboard_led(&led_chan, &led_encoder);

    // Example: Set the onboard LED to solid green
    set_onboard_led_color(led_chan, led_encoder, 0, 255, 0);

    setup_gpio_output();// mode_setup is updated
    s_spi_idle_sem = xSemaphoreCreateBinary();
    configASSERT(s_spi_idle_sem != NULL);

    if (mode_state == 1) {

        ESP_LOGI(TAG, "Mode: WIRED (FTDI)");

        data_ready_queue = xQueueCreate(2, sizeof(sample_frame_t));
        free_sample_queue = xQueueCreate(2, sizeof(uint8_t));
        uint8_t sample_buffer_id = 0;
        xQueueSend(free_sample_queue, &sample_buffer_id, 0);
        sample_buffer_id = 1; 
        xQueueSend(free_sample_queue, &sample_buffer_id, 0);

        
        init_control_uart();
        
       init_spi_on_core1();
       lcd_cam_init_hw();
        configure_lcd_gpio();
        lcd_dma_ring_init();
        lcd_cam_gdma_start();
        
        
        xTaskCreatePinnedToCore(lcd_transmit_task, "lcd_tx", 8192, NULL, 5, NULL, 0);
        setup_timer();
        xTaskCreatePinnedToCore(spectrometer_stream_task,"spi_stream",8192,NULL,configMAX_PRIORITIES - 1,(TaskHandle_t *)&s_stream_task,1);

        // Add the new UART control task
        xTaskCreatePinnedToCore(uart_control_task, "uart_ctrl", 2048, NULL, 4, NULL, 0); 
    } 

        
    else {ESP_LOGI(TAG, "Mode: WIRELESS (WiFi)");

        // 1. Initialize NVS (Required for Wi-Fi stack)
        esp_err_t ret = nvs_flash_init();
        if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            ret = nvs_flash_init();
        }
        ESP_ERROR_CHECK(ret);

        // 2. Setup Queues
        data_ready_queue = xQueueCreate(2, sizeof(sample_frame_t));
        free_sample_queue = xQueueCreate(2, sizeof(uint8_t));
        uint8_t sample_buffer_id = 0;
        xQueueSend(free_sample_queue, &sample_buffer_id, 0);
        sample_buffer_id = 1; 
        xQueueSend(free_sample_queue, &sample_buffer_id, 0);

        // 3. Initialize Hardware Components
       init_spi_on_core1();
        setup_timer();
        xTaskCreatePinnedToCore(spectrometer_stream_task,"spi_stream",8192,NULL,configMAX_PRIORITIES - 1,(TaskHandle_t *)&s_stream_task,1);
        // 4. Start Wi-Fi Access Point
        esp_log_level_set("wifi", ESP_LOG_VERBOSE);
        wifi_init_softap();

        // 5. Create Wireless Tasks (UDP command handler and UDP streaming forwarder)
        xTaskCreatePinnedToCore(udp_command_task, "udp_cmd", 4096, NULL, 4, NULL, 0);
        xTaskCreatePinnedToCore(udp_data_task, "udp_data_tx", 4096, NULL, 5, NULL, 0);
    }

}