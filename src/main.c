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

// Humidity registers
#define HUM_MSB 0x25
#define HUM_LSB 0x26

// Gas registers
#define GAS_MSB 0x2A
#define GAS_LSB 0x2B
#define CTRL_GAS_0 0x70
#define CTRL_GAS_1 0x71
#define GAS_WAIT_0 0x64
#define RES_HEAT_0 0x5A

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

// Humidity calibration registers
#define PAR_H1_LSB 0xE2
#define PAR_H1_MSB 0xE3
#define PAR_H2_LSB 0xE1
#define PAR_H2_MSB 0xE2
#define PAR_H3     0xE4
#define PAR_H4     0xE5
#define PAR_H5     0xE6
#define PAR_H6     0xE7
#define PAR_H7     0xE8

// Gas calibration registers
#define PAR_G1     0xED
#define PAR_G2_LSB 0xEB
#define PAR_G2_MSB 0xEC
#define PAR_G3     0xEE
#define RES_HEAT_RANGE 0x02
#define RES_HEAT_VAL 0x00
#define RANGE_SWITCHING_ERROR 0x04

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

// Humidity Callibration values
static uint16_t par_h1;
static uint16_t par_h2;
static int8_t   par_h3;
static int8_t   par_h4;
static int8_t   par_h5;
static uint8_t  par_h6;
static int8_t   par_h7;

// Gas Callibration Values
static int8_t par_g1;
static int16_t par_g2;
static int8_t par_g3;
static uint8_t res_heat_range;
static int8_t res_heat_val;
static int8_t range_switching_error;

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

static uint8_t gas_register_code(uint32_t target_temp, uint32_t amb_temp){
    // this function calculates the hex code to send to the res_heat register
    // based on user inputted target hot plate temperature and the ambient temperature
    // surrounding the sensor. For more information, refer to pg 21 of the datasheet
    int32_t var1;
    int32_t var2;
    int32_t var3;
    int32_t var4;
    int32_t var5;
    int32_t res_heat_x100;
    uint8_t res_heat_x;

    var1 = (((int32_t)amb_temp * par_g3) / 10) << 8; 
    var2 = (par_g1 + 784) * (((((par_g2 + 154009) * target_temp * 5) / 100) + 3276800) / 10); 
    var3 = var1 + (var2 >> 1); 
    var4 = (var3 / (res_heat_range + 4)); 
    var5 = (131 * res_heat_val) + 65536; 
    res_heat_x100 = (int32_t)(((var4 / var5) - 250) * 34); 
    res_heat_x = (uint8_t)((res_heat_x100 + 50) / 100);

    return res_heat_x;
}

static esp_err_t bme680_param_calibration(void){
    //buffer to temporarily store retrieved values
    uint8_t buff[3];

    // bosch parameters are retrieved from the chip,
    // for parameters that are 2 bytes as specified
    // by the bosch datasheet, MSB byte is properly shifted into place
    bme680_read(bme680_handle,PAR_T1,buff,2);
    par_t1 = (((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_T2,buff,2);
    par_t2 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_T3,buff,1);
    par_t3 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P1,buff,2);
    par_p1 = ((uint16_t)buff[1] << 8) | buff[0];

    bme680_read(bme680_handle,PAR_P2,buff,2);
    par_p2 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P3,buff,1);
    par_p3 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P4,buff,2);
    par_p4 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P5,buff,2);
    par_p5 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P6,buff,1);
    par_p6 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P7,buff,1);
    par_p7 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_P8,buff,2);
    par_p8 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P9,buff,2);
    par_p9 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);

    bme680_read(bme680_handle,PAR_P10,buff,1);
    par_p10 = buff[0];

    bme680_read(bme680_handle,PAR_H2_LSB,buff,3);
    // humidity paramters are in a different format
    // since h1 is E2[3:0] / E3, we shift E3 to the upper 8 bits
    // and extract [3:0] from E2 for the lower 8
    par_h1 = ((uint16_t)buff[2] << 4 | (buff[1] & 0x0F));
    // format is E2[7:4] / E1, so E1 is shifted to the 8 upper bits
    // and [7:4] is shifted to the lower 8 from E2
    par_h2 = ((uint16_t)buff[0] << 4 | buff[1] >> 4);
    

    bme680_read(bme680_handle,PAR_H3,buff,1);
    par_h3 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_H4,buff,1);
    par_h4 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_H5,buff,1);
    par_h5 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_H6,buff,1);
    par_h6 = (int8_t)buff[0];

    bme680_read(bme680_handle,PAR_H7,buff,1);
    par_h7 = (int8_t)buff[0];

    bme680_read(bme680_handle, PAR_G1, buff, 1);
    par_g1 = (int8_t)buff[0];

    bme680_read(bme680_handle, PAR_G2_LSB, buff, 2);
    par_g2 = (int16_t)(((uint16_t)buff[1] << 8) | buff[0]);
    bme680_read(bme680_handle, PAR_G3, buff, 1);
    par_g3 = (int8_t)buff[0];

    bme680_read(bme680_handle, RES_HEAT_RANGE, buff, 1);
    res_heat_range = (buff[0] & 0x30) >> 4;

    bme680_read(bme680_handle, RES_HEAT_VAL, buff, 1);
    res_heat_val = (int8_t)buff[0];

    bme680_read(bme680_handle, RANGE_SWITCHING_ERROR, buff, 1);

    range_switching_error = (int8_t)((buff[0] & 0xF0));

    return ESP_OK;

}

static esp_err_t bme680_init(void){
    // parameters are retreived from chip
    ESP_ERROR_CHECK(bme680_param_calibration());
    // as recommeneded by page 15 of the datasheet
    // humidity oversampling set to 1x
    ESP_ERROR_CHECK(bme680_write(bme680_handle,HUMIDITY_OVERSAMPLING,0x01));



    return ESP_OK;

}


static esp_err_t bme680_ir_filter(uint8_t coefficient){
    // this function allows for use of the additional ir filter included in the chip,
    // to be fleshed out in a future update.
    uint8_t reg;

    switch (coefficient)
    {
        case 0:   reg = 0x00; break;
        case 1:   reg = 0x04; break;
        case 3:   reg = 0x08; break;
        case 7:   reg = 0x0C; break;
        case 15:  reg = 0x10; break;
        case 31:  reg = 0x14; break;
        case 63:  reg = 0x18; break;
        case 127: reg = 0x1C; break;

        default:
            return ESP_ERR_INVALID_ARG;
    }

    bme680_write(bme680_handle, IIR_REGISTER, reg);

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

static float pressure_compensation(uint32_t press_adc){
    // this function mathematically corrects the raw pressure adc value,
    // sourced from pg 18 of the datasheet
    double var1;
    double var2;
    double var3;
    double press_comp;
    var1 = ((double)t_fine / 2.0) - 64000.0; 
    var2 = var1 * var1 * ((double)par_p6 / 131072.0); 
    var2 = var2 + (var1 * (double)par_p5 * 2.0); 
    var2 = (var2 / 4.0) + ((double)par_p4 * 65536.0); 
    var1 = ((((double)par_p3 * var1 * var1) / 16384.0) + ((double)par_p2 * var1)) / 524288.0; 
    var1 = (1.0 + (var1 / 32768.0)) * (double)par_p1; 
    press_comp = 1048576.0 - (double)press_adc; 
    press_comp = ((press_comp - (var2 / 4096.0)) * 6250.0) / var1; 
    var1 = ((double)par_p9 * press_comp * press_comp) / 2147483648.0; 
    var2 = press_comp * ((double)par_p8 / 32768.0); 
    var3 = (press_comp / 256.0) * (press_comp / 256.0) * (press_comp / 256.0) * (par_p10 / 131072.0); 
    press_comp = press_comp + (var1 + var2 + var3 + ((double)par_p7 * 128.0)) / 16.0;

    return (press_comp / 100.0f);
}

static float humidity_compensation(double temp_comp, uint32_t hum_adc){
     // this function mathematically corrects the raw humidity adc value,
    // sourced from pg 20 of the datasheet
    double var1;
    double var2;
    double var3;
    double var4;
    double hum_comp;

    var1 = hum_adc - (((double)par_h1 * 16.0) + (((double)par_h3 / 2.0) * temp_comp)); 
    var2 = var1 * (((double)par_h2 / 262144.0) * (1.0 + (((double)par_h4 / 16384.0) 
    * temp_comp) + (((double)par_h5 / 1048576.0) * temp_comp * temp_comp))); 
    var3 = (double)par_h6 / 16384.0; 
    var4 = (double)par_h7 / 2097152.0; 
    hum_comp = var2 + ((var3 + (var4 * temp_comp)) * var2 * var2);

    return (hum_comp);
}


static float gas_resistance_compensation(uint16_t gas_adc, uint16_t gas_range){
     // this function mathematically corrects the gas resistance adc value,
    // sourced from pg 22 of the datasheet
    const double const_array1[16] = {1.0,1.0,1.0,1.0,
                                     1.0, 0.99, 1.0, 0.992,
                                     1.0, 1.0, 0.998, 0.995,
                                     1.0, 0.99, 1.0, 1.0};
    const double const_array2[16] = {8000000.0, 4000000.0, 2000000.0, 1000000.0,
                                     499500.4995, 248262.1648, 125000.0, 63004.03226,
                                     31281.28128, 15625.0, 7812.5, 3906.25,
                                     1953.125, 976.5625, 488.28125, 244.140625};
    double var1;
    double gas_res;

    var1 = (1340.0 + 5.0 * range_switching_error) * const_array1[gas_range]; 
    gas_res = var1 * const_array2[gas_range] / (gas_adc - 512.0 + var1);

    return ((float)gas_res / 1000.0f);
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

static esp_err_t bme680_pressure_read(float *pressure_hpa)
{
    if (pressure_hpa == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t temp_data[3];
    uint8_t press_data[3];

    ESP_ERROR_CHECK(bme680_write(bme680_handle, TEMP_OVERSAMPLING, 0x45));

    ESP_ERROR_CHECK(bme680_read(bme680_handle,TEMP_MSB, temp_data, 3));
    // measurement is stored in the 24 bit array, 
    // has to be recomposed into an integer
    // MSB LSB XLSB
    uint32_t temp_adc =
    ((uint32_t)temp_data[0] <<12 | (uint32_t)temp_data[1] << 4 
    | (uint32_t)temp_data[2] >> 4);

    // temp reading is then run through compensation arithmetic and saved
    // to the address passed into the function
    temp_compensation(temp_adc);

    ESP_ERROR_CHECK(bme680_read(bme680_handle, PRESS_MSB, press_data, 3));

    uint32_t press_adc =
        ((uint32_t)press_data[0] << 12) |
        ((uint32_t)press_data[1] << 4)  |
        ((uint32_t)press_data[2] >> 4);

    *pressure_hpa = pressure_compensation(press_adc);

    return ESP_OK;
}

static esp_err_t bme680_humidity_read(float *humidity_RH){
    if (humidity_RH == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t temp_data[3];
    uint8_t humidity_data[2];

    ESP_ERROR_CHECK(bme680_write(bme680_handle, TEMP_OVERSAMPLING, 0x41));

    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_ERROR_CHECK(bme680_read(bme680_handle,TEMP_MSB, temp_data, 3));
    // measurement is stored in the 24 bit array, 
    // has to be recomposed into an integer
    // MSB LSB XLSB
    uint32_t temp_adc =
    ((uint32_t)temp_data[0] <<12 | (uint32_t)temp_data[1] << 4 
    | (uint32_t)temp_data[2] >> 4);

    // temp reading is then run through compensation arithmetic and saved
    // to the address passed into the function
    float temp_c = temp_compensation(temp_adc);

    ESP_ERROR_CHECK(bme680_read(bme680_handle, HUM_MSB, humidity_data, 2));

    uint16_t hum_adc = ((uint16_t)humidity_data[0] << 8) |humidity_data[1];

    *humidity_RH = humidity_compensation(temp_c, hum_adc);

    return ESP_OK;

}

static esp_err_t bme680_gas_read(float *gas_ohms){
    uint8_t gas_data[2];
    
    uint8_t res_gas = gas_register_code(300,25);

    ESP_ERROR_CHECK(bme680_write(bme680_handle,RES_HEAT_0,res_gas));

    ESP_ERROR_CHECK(bme680_write(bme680_handle,GAS_WAIT_0,0x59));

    ESP_ERROR_CHECK(bme680_write(bme680_handle,CTRL_GAS_1,0x10));

    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_ERROR_CHECK(bme680_read(bme680_handle, GAS_MSB, gas_data, 2));

    uint16_t gas_adc = ((uint16_t)gas_data[0] << 2) | ((uint16_t)gas_data[1] >> 6);

    uint16_t gas_range =((uint16_t)gas_data[1] & 0x0F);

    *gas_ohms = gas_resistance_compensation(gas_adc, gas_range);

    bool gas_valid  = (gas_data[1] & 0x20) != 0;
    bool heat_stable = (gas_data[1] & 0x10) != 0;

    if (!gas_valid || !heat_stable) {
        printf("Gas invalid: valid=%d stable=%d\n",
           gas_valid,
           heat_stable);

        return ESP_ERR_INVALID_STATE;
    }

    return ESP_OK;

}

static esp_err_t bme680_read_all(float *temperature_celsius, float *pressure_hpa, 
                                 float *humidity_RH, float *gas_ohms){
        uint8_t temp_data[3];
        uint8_t press_data[3];
        uint8_t humidity_data[2];
        uint8_t gas_data[2];

        uint8_t res_gas = gas_register_code(300,25);

        bme680_write(bme680_handle, TEMP_OVERSAMPLING, 0x45);

        ESP_ERROR_CHECK(bme680_write(bme680_handle,RES_HEAT_0,res_gas));

        ESP_ERROR_CHECK(bme680_write(bme680_handle,GAS_WAIT_0,0x59));

        ESP_ERROR_CHECK(bme680_write(bme680_handle,CTRL_GAS_1,0x10));

        ESP_ERROR_CHECK(bme680_read(bme680_handle,TEMP_MSB, temp_data, 3));

        // measurement is stored in the 24 bit array, 
        // has to be recomposed into an integer
        // MSB LSB XLSB
        uint32_t temp_adc =
        ((uint32_t)temp_data[0] <<12 | (uint32_t)temp_data[1] << 4 
        | (uint32_t)temp_data[2] >> 4);

        // temp reading is then run through compensation arithmetic and saved
        // to the address passed into the function
        *temperature_celsius = temp_compensation(temp_adc);
        float temp_c = temp_compensation(temp_adc);

        ESP_ERROR_CHECK(bme680_read(bme680_handle, PRESS_MSB, press_data, 3));

        uint32_t press_adc =
            ((uint32_t)press_data[0] << 12) |
            ((uint32_t)press_data[1] << 4)  |
            ((uint32_t)press_data[2] >> 4);

        *pressure_hpa = pressure_compensation(press_adc);

        ESP_ERROR_CHECK(bme680_read(bme680_handle, HUM_MSB, humidity_data, 2));

        uint16_t hum_adc = ((uint16_t)humidity_data[0] << 8) |humidity_data[1];

        *humidity_RH = humidity_compensation(temp_c, hum_adc);

        vTaskDelay(pdMS_TO_TICKS(200));
        ESP_ERROR_CHECK(bme680_read(bme680_handle, GAS_MSB, gas_data, 2));

        uint16_t gas_adc = ((uint16_t)gas_data[0] << 2) | ((uint16_t)gas_data[1] >> 6);

        uint16_t gas_range =((uint16_t)gas_data[1] & 0x0F);

        *gas_ohms = gas_resistance_compensation(gas_adc, gas_range);

        bool gas_valid  = (gas_data[1] & 0x20) != 0;
        bool heat_stable = (gas_data[1] & 0x10) != 0;

        if (!gas_valid || !heat_stable) {
            printf("Gas invalid: valid=%d stable=%d\n",
               gas_valid,
               heat_stable);

            return ESP_ERR_INVALID_STATE;
        }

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
    // example code includes functions to run individual measurements or all measurements
    bme680_setup();
    
    float temp_c = 0.0f;
    float pressure_hpa = 0.0f;
    float humidity_RH = 0.0f;
    float gas = 0.0f;

    while (1){
        esp_err_t t_read = bme680_temp_read(&temp_c);
        esp_err_t p_read = bme680_pressure_read(&pressure_hpa);
        esp_err_t h_read = bme680_humidity_read(&humidity_RH);
        esp_err_t g_read = bme680_gas_read(&gas);

    if (t_read == ESP_OK && p_read == ESP_OK && h_read == ESP_OK && g_read == ESP_OK) {
        printf("Temperature: %.2f C\n", temp_c);
        printf("Pressure: %.2f hPa\n", pressure_hpa);
        printf("Humidity: %.2f RH\n", humidity_RH);
        printf("Gas: %.2f kohms\n", gas);
    } else {
        printf("Read error\n");
    }

    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(1000));
    }
}