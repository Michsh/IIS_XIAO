#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>

/* --- Hardware Setup --- */
#define ACCEL_NODE DT_NODELABEL(my_accelerometer)
static const struct spi_dt_spec spi_dev = SPI_DT_SPEC_GET(ACCEL_NODE, SPI_WORD_SET(8) | SPI_TRANSFER_MSB, 0);

/* --- LED Setup --- */
#define LED0_NODE DT_ALIAS(led0)
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(LED0_NODE, gpios);

/* --- STMicroelectronics Registers --- */
#define IIS3D_WHO_AM_I           0x0F
#define IIS3D_CTRL1_XL           0x10
#define IIS3D_CTRL3_C            0x12
#define IIS3D_FIFO_CTRL3         0x09
#define IIS3D_FIFO_CTRL4         0x0A
#define IIS3D_COUNTER_BDR_REG1   0x0B
#define IIS3D_INT1_CTRL          0x0D
#define IIS3D_INT2_CTRL          0x0E
#define IIS3D_FIFO_STATUS_BASE   0x3A 
#define IIS3D_FIFO_DATA_OUT_BASE 0x78 
#define IIS3D_G_CODE             0x08 

/* --- Basic SPI Functions --- */
uint8_t read_register(uint8_t reg) {
    uint8_t reg_addr = reg | 0x80;
    uint8_t tx_buffer[2] = {reg_addr, 0x00};
    uint8_t rx_buffer[2] = {0x00, 0x00};

    struct spi_buf tx_buf = {.buf = tx_buffer, .len = 2};
    struct spi_buf rx_buf = {.buf = rx_buffer, .len = 2};
    struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
    struct spi_buf_set rx = {.buffers = &rx_buf, .count = 1};

    spi_transceive_dt(&spi_dev, &tx, &rx);
    return rx_buffer[1]; 
}

void write_register(uint8_t reg, uint8_t value) {
    uint8_t tx_buffer[2] = {reg & 0x7F, value}; 
    struct spi_buf tx_buf = {.buf = tx_buffer, .len = 2};
    struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
    spi_write_dt(&spi_dev, &tx);
}

void read_any_into(uint8_t reg, uint8_t* buffer, int length) {
    uint8_t reg_addr = reg | 0x80; 

    struct spi_buf tx_bufs[] = {{.buf = &reg_addr, .len = 1}};
    struct spi_buf_set tx = {.buffers = tx_bufs, .count = 1};

    uint8_t dummy_rx;
    struct spi_buf rx_bufs[] = {
        {.buf = &dummy_rx, .len = 1},
        {.buf = buffer, .len = length} 
    };
    struct spi_buf_set rx = {.buffers = rx_bufs, .count = 2};

    spi_transceive_dt(&spi_dev, &tx, &rx);
}

/* --- Global Tracker for Lost Data --- */
int fifo_overflow_count = 0;

int read_IIS_AvailableSamples() {    
    uint8_t status[2];
    read_any_into(IIS3D_FIFO_STATUS_BASE, status, 2);
    
    /* THE PICO OVERFLOW CHECK: Bit 6 (0x40) of FIFO_STATUS2 is the Overflow Flag */
    if (status[1] & 0x40) {
        fifo_overflow_count++;
    }
    
    return status[0] + ((status[1] & 0x03) << 8);
}

/* --- Global RAM Allocation --- */
#define MAX_SAMPLES 26667
uint8_t csv_samples[MAX_SAMPLES * 6];

/* NUMĂRUL MAGIC DMA: 36 sample-uri */
#define DMA_MAX_CHUNK 36
uint8_t raw_burst[DMA_MAX_CHUNK * 7];

/* --- Main Logic --- */
int main(void)
{   
    if (device_is_ready(led.port)) {
        gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE); 
    }

    k_msleep(5000); 

    if (!spi_is_ready_dt(&spi_dev)) {
        printf("ERROR: SPI device not ready!\n");
        return 0;
    }

    uint8_t who_am_i = read_register(IIS3D_WHO_AM_I);
    if (who_am_i != 0x7B) {
        printf("ERROR: IIS3DWB Not Found!\n");
        return 0;
    }
    printf("SUCCESS! Sensor responded with 0x7B. Starting recording...\n");

    /* Setup Sensor */
    write_register(IIS3D_CTRL1_XL, 0x00);         
    write_register(IIS3D_FIFO_CTRL3, 0x0A);       
    write_register(IIS3D_FIFO_CTRL4, 0x01);       
    write_register(IIS3D_COUNTER_BDR_REG1, 0x80); 
    write_register(IIS3D_INT1_CTRL, 0x01);        
    write_register(IIS3D_INT2_CTRL, 0x01);        
    write_register(IIS3D_CTRL3_C, 0x44);          
    
    write_register(IIS3D_CTRL1_XL, 0xA0 | IIS3D_G_CODE); 
    
    printf("\nRecording silently at max speed for 1 second...\n");

    /* Reset Counters & Golire FIFO */
    fifo_overflow_count = 0;
    write_register(IIS3D_FIFO_CTRL4, 0x00); 
    write_register(IIS3D_FIFO_CTRL4, 0x01); 

    /* START ÎNREGISTRARE BRUTĂ */
    int total_samples_saved = 0;
    uint32_t start_time = k_uptime_get_32();
    
    gpio_pin_set_dt(&led, 1);

    while ((k_uptime_get_32() - start_time) < 1500 && total_samples_saved < MAX_SAMPLES) {
        
        int samples_in_fifo = read_IIS_AvailableSamples();
        
        while (samples_in_fifo > 0 && total_samples_saved < MAX_SAMPLES) {
            
            int chunk = (samples_in_fifo > DMA_MAX_CHUNK) ? DMA_MAX_CHUNK : samples_in_fifo;
            
            read_any_into(IIS3D_FIFO_DATA_OUT_BASE, raw_burst, chunk * 7);

            for (int i = 0; i < chunk; i++) {
                if (total_samples_saved < MAX_SAMPLES) {
                    uint8_t *src = &raw_burst[i * 7 + 1]; 
                    uint8_t *dest = &csv_samples[total_samples_saved * 6];
                    
                    dest[0] = src[0]; dest[1] = src[1]; 
                    dest[2] = src[2]; dest[3] = src[3]; 
                    dest[4] = src[4]; dest[5] = src[5]; 
                    
                    total_samples_saved++;
                }
            }
            samples_in_fifo -= chunk;
        }
    }

    gpio_pin_set_dt(&led, 0);

    /* Oprim Senzorul */
    write_register(IIS3D_CTRL1_XL, 0x00); 

    float sensitivity = 0.0f;
    switch(IIS3D_G_CODE) {
        case 0x00: sensitivity = 0.000061f; break; 
        case 0x08: sensitivity = 0.000122f; break; 
        case 0x0C: sensitivity = 0.000244f; break; 
        case 0x04: sensitivity = 0.000488f; break; 
        default:   sensitivity = 0.000061f; break; 
    }

    /* Print Results & Blink LED */
    printf("\n   X (g),    Y (g),    Z (g)\n");
    for(int i = 0; i < total_samples_saved; i++) {
        int off = i * 6;
        
        int16_t x_raw = (int16_t)((csv_samples[off + 1] << 8) | csv_samples[off + 0]);
        int16_t y_raw = (int16_t)((csv_samples[off + 3] << 8) | csv_samples[off + 2]);
        int16_t z_raw = (int16_t)((csv_samples[off + 5] << 8) | csv_samples[off + 4]);

        float x_g = x_raw * sensitivity;
        float y_g = y_raw * sensitivity;
        float z_g = z_raw * sensitivity;

        printf("%8.4f, %8.4f, %8.4f\n", x_g, y_g, z_g);
        
        if (i % 300 == 0) {
            gpio_pin_toggle_dt(&led);
        }

        if ((i + 1) % 3 == 0) {
            k_msleep(15); 
        }
    }

    gpio_pin_set_dt(&led, 0);

    /* THE DIAGNOSTICS REPORT */
    printf("======================================\n");
    printf("Total Samples Saved: %d\n", total_samples_saved);
    printf("FIFO Overflows Detected: %d\n", fifo_overflow_count);
    
    if (fifo_overflow_count > 0) {
        printf("WARNING: SPI is too slow! Sensor bucket overflowed and data was overwritten.\n");
    } else {
        printf("SUCCESS: Zero data loss! Perfect SPI sync.\n");
    }
    printf("Run complete.\n");

    return 0;
}