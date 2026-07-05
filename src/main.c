#include <stdio.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"


// I2C Definitions
#define I2C_SDA        GPIO_NUM_8
#define I2C_SCL        GPIO_NUM_9
#define I2C_PORT       I2C_NUM_0
#define I2C_FREQ_HZ    100000
// General BME680 Definitions
#define BME680_ADDR        0x77
#define CHIP_ID_REGISTER   0xD0
#define CHIP_ID            0x61
// Oversampling Config
#define HUMIDITY_OVERSAMPLING 0x72
#define TEMP_OVERSAMPLING 0x74
#define PRESSURE_OVERSAMPLING 0x74


// Temperature Registers
#define TEMP_MSB 0x22
#define TEMP_LSB 0x23
#define TEMP_XLSB 0x24
#define PAR_T1 0xE9
#define PAR_T2 0x8A
#define PAR_T3 0x8C

// Pressure Registers
#define PRESS_MSB  0x1F
#define PRESS_LSB  0x20
#define PRESS_XLSB 0x21

// Pressure calibration registers
#define PAR_P1  0x8E
#define PAR_P2  0x90
#define PAR_P3  0x92
#define PAR_P4  0x94
#define PAR_P5  0x96
#define PAR_P7  0x98
#define PAR_P6  0x99
#define PAR_P8  0x9C
#define PAR_P9  0x9E
#define PAR_P10 0xA0

// Temperature calibration values
static uint16_t par_t1;
static int16_t  par_t2;
static int8_t   par_t3;
static int32_t  t_fine;

//  Pressure calibration values
static uint16_t par_p1;
static int16_t  par_p2;
static int8_t   par_p3;
static int16_t  par_p4;
static int16_t  par_p5;
static int8_t   par_p6;
static int8_t   par_p7;
static int16_t  par_p8;
static int16_t  par_p9;
static uint8_t  par_p10;

// IIR Filter Registers
#define IIR_REGISTER 0x75



// Handlers
static i2c_master_bus_handle_t bus_handle = NULL;
static i2c_master_dev_handle_t bme680_handle = NULL;


static esp_err_t bme680_write(i2c_master_dev_handle_t bme680_handle,
                                 uint8_t reg,
                                 uint8_t value)
{
    //Buffer to send data, bme680 data is only 8 bits
    uint8_t buf[2];
    buf[0] = reg;
    buf[1] = value;
    // i2c sdk function transmits 2 bytes
    // with a 1000 ms wait timeout
    return i2c_master_transmit(
        bme680_handle,
        buf,
        2,
        1000
    );
}

static esp_err_t bme680_read(i2c_master_dev_handle_t bme680_handle,
                                  uint8_t reg,
                                  uint8_t *data,
                                  size_t len)
{   // receives data from the address specified by the reg variable
    // transmits 1 byte of data
    // data specifies the buffer to store received data
    // len specifies the # of bytes to be read
    // 1000 ms wait timeout
    return i2c_master_transmit_receive(
        bme680_handle,
        &reg,
        1,
        data,
        len,
        1000
    );
}

static esp_err_t bme680_param_calibration(void){
    //buffer to temporarily store retrieved values
    uint8_t buff[2];

    // bosch parameters are retrieved from the chip,
    // for parameters that are 2 bytes as specified
    // by the bosch datasheet, MSB byte is properly shifted into place
    bme680_read(bme680_handle,PAR_T1,buff,2);
    par_t1 = (((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_T2,buff,2);
    par_t2 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_T3,buff,1);
    par_t3 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P1,buff,1);
    par_p1 = ((uint16_t)buff[1] << 8) | buff[0];

    bme680_read(bme680_handle,PAR_P2,buff,1);
    par_p2 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P3,buff,1);
    par_p3 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P4,buff,1);
    par_p4 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P5,buff,1);
    par_p5 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P6,buff,1);
    par_p6 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P7,buff,1);
    par_p7 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P8,buff,1);
    par_p8 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P9,buff,1);
    par_p9 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P10,buff,1);
    par_p10 = buff[0];

    return ESP_OK;

}

static esp_err_t bme680_init(void){
    // parameters are retreived from chip
    ESP_ERROR_CHECK(bme680_param_calibration());
    // as recommeneded by page 15 of the datasheet
    // humidity oversampling set to 1x
    ESP_ERROR_CHECK(bme680_write(bme680_handle,HUMIDITY_OVERSAMPLING,0x01));

    // 0b01000001 
    // sets temp sampling to 2x, binary breakdown specified on pg 28
    ESP_ERROR_CHECK(bme680_write(bme680_handle,TEMP_OVERSAMPLING,0x41));

    return ESP_OK;

}

static float temp_compensation(uint32_t temp_adc){
    // uses compensation equations specified by bosch on pg 17
    double var1;
    double var2;
    double temp_comp;

    var1 = (((double)temp_adc / 16384.0) -((double)par_t1 / 1024.0)) *
            (double)par_t2;
    var2 = ((((double)temp_adc / 131072.0) - ((double)par_t1 / 8192.0)) *
            (((double)temp_adc / 131072.0) - ((double)par_t1 / 8192.0)) *
            ((double)par_t3 * 16.0));
    t_fine = var1 + var2;
    temp_comp = ((t_fine * 5) + 128) >> 8;

    //temp comp is scaled by 100, so divide to get actual number
    return (temp_comp / 100.0f);

}

static esp_err_t bme680_temp_read(float *temperature_celsius){
    uint8_t data[3];
    //instructs the bme to take a measurement on forced mode
    ESP_ERROR_CHECK(bme680_write(bme680_handle,TEMP_OVERSAMPLING,0x41));
    // allows time for measurement to be taken
    vTaskDelay(pdMS_TO_TICKS(100));
    // measurement is read
    ESP_ERROR_CHECK(bme680_read(bme680_handle,TEMP_MSB, data, 3));
    // measurement is stored in the 24 bit array, 
    // has to be recomposed into an integer
    // MSB LSB XLSB
    uint32_t temp_adc =
    ((uint32_t)data[0] <<12 | (uint32_t)data[1] << 4 
    | (uint32_t)data[2] >> 4);

    // temp reading is then run through compensation arithmetic and saved
    // to the address passed into the function
    *temperature_celsius = temp_compensation(temp_adc);

    return ESP_OK;
}

static void i2c_bus_init(void)
{   // i2c master bus is initialized
    // struct paramters found in the 
    // i2c_master header file
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .flags.enable_internal_pullup = true,
    };
    // initalizes config onto bus_handle
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));
}

static void bme680_i2c_add_device(void)
{
    // proccess for master bus is repeated for slave bus
    i2c_device_config_t bme680_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BME680_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    ESP_ERROR_CHECK(i2c_master_bus_add_device(
        bus_handle,
        &bme680_config,
        &bme680_handle
    ));

    printf("BME680 added on I2C address 0x%02X\n", BME680_ADDR);
    fflush(stdout);
}

static void bme680_setup(void)
{
    // initialization function to be used in main
    printf("Starting I2C master test...\n");
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(1000));

    i2c_bus_init();
    bme680_i2c_add_device();

    ESP_ERROR_CHECK(bme680_init());
}


void app_main(void)
{

    bme680_setup();
    
    while(1) {
        float temp_c = 0.0f;
        esp_err_t t_read = bme680_temp_read(&temp_c);
        if (t_read == ESP_OK){
            printf("Temperature: %.2f C\n", temp_c);
        }
        else {
            printf("Error");
        }

        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(1000));

    }
}