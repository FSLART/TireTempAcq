#include "sensor_test.h"
#include "i2c.h"
#include "rn4871.h"
#include "MLX90641_I2C_Driver.h"
#include "MLX90641_API.h"
#include <math.h>

#define MLX90614_ADDR        0x5AU
#define MLX90641_ADDR        0x33U
#define MLX90641_STATUS      0x8000U
#define MLX90641_CONTROL     0x800DU
#define MLX90641_FRAME_MS    1500U
#define SCL_PIN              GPIO_PIN_6
#define SDA_PIN              GPIO_PIN_7

typedef enum {
    TEST_PROBING,
    TEST_NO_SENSOR,
    TEST_WAITING_SUBPAGES,
    TEST_OK,
    TEST_BUS_ERROR,
    TEST_BAD_PEC,
    TEST_BAD_DATA,
    TEST_BAD_CALIBRATION,
    TEST_FRAME_TIMEOUT,
} TestState;

typedef struct {
    TestState state;
    uint32_t samples, errors, hal_error;
    int32_t calibration_code;
    uint32_t address, scl, sda, subpage, subpages_seen;
    float ambient_c, object_c, min_c, max_c, sensor_vdd;
    float pixels_c[12][16];
} SensorTest;

volatile SensorTest sensor_test;

static paramsMLX90641 calibration;
static uint16_t eeprom[832];
static uint16_t frame[242];
static float temperatures[192];
static uint32_t frame_start;
static uint8_t frame_pending;

static void read_bus_levels(void)
{
    sensor_test.scl = HAL_GPIO_ReadPin(GPIOB, SCL_PIN);
    sensor_test.sda = HAL_GPIO_ReadPin(GPIOB, SDA_PIN);
}

static HAL_StatusTypeDef init_bus(void)
{
    GPIO_InitTypeDef gpio = {
        .Pin = SCL_PIN | SDA_PIN, .Mode = GPIO_MODE_OUTPUT_OD,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };

    HAL_GPIO_WritePin(HEARTBEAT_GPIO_Port, HEARTBEAT_Pin, GPIO_PIN_RESET);
    HAL_I2C_DeInit(&hi2c1);
    HAL_GPIO_WritePin(GPIOB, SCL_PIN | SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOB, &gpio);

    // A debugger reset can leave the sensor waiting for the end of a read.
    if (HAL_GPIO_ReadPin(GPIOB, SCL_PIN) && !HAL_GPIO_ReadPin(GPIOB, SDA_PIN)) {
        for (unsigned clock = 0; clock < 9 && !HAL_GPIO_ReadPin(GPIOB, SDA_PIN); ++clock) {
            HAL_GPIO_WritePin(GPIOB, SCL_PIN, GPIO_PIN_RESET);
            HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, SCL_PIN, GPIO_PIN_SET);
            HAL_Delay(1);
        }
        HAL_GPIO_WritePin(GPIOB, SCL_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, SDA_PIN, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, SCL_PIN, GPIO_PIN_SET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, SDA_PIN, GPIO_PIN_SET);
    }

    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    HAL_StatusTypeDef status = HAL_I2C_Init(&hi2c1);
    read_bus_levels();
    return status;
}

static TestState read_mlx90614(uint8_t command, float *temperature)
{
    uint8_t response[3];
    if (HAL_I2C_Mem_Read(&hi2c1, MLX90614_ADDR << 1, command,
                         I2C_MEMADD_SIZE_8BIT, response, sizeof(response), 50) != HAL_OK) {
        return TEST_BUS_ERROR;
    }

    const uint8_t bytes[] = {MLX90614_ADDR << 1, command, (MLX90614_ADDR << 1) | 1,
                             response[0], response[1]};
    uint8_t pec = 0;
    for (unsigned i = 0; i < sizeof(bytes); ++i) {
        pec ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            pec = (uint8_t)((pec << 1) ^ ((pec & 0x80) ? 0x07 : 0));
        }
    }
    if (pec != response[2]) {
        return TEST_BAD_PEC;
    }

    uint16_t raw = (uint16_t)(response[0] | (response[1] << 8));
    if (raw & 0x8000) {
        return TEST_BAD_DATA;
    }
    *temperature = raw * 0.02f - 273.15f;
    return TEST_OK;
}

int MLX90641_I2CRead(uint8_t address, uint16_t reg, uint16_t words, uint16_t *data)
{
    if (frame_pending && reg == MLX90641_STATUS) {
        if (HAL_GetTick() - frame_start >= MLX90641_FRAME_MS) {
            return -1;
        }
        HAL_Delay(2);
    }

    // Allow roughly twice the transfer time at 100 kHz, including the EEPROM dump.
    if (HAL_I2C_Mem_Read(&hi2c1, address << 1, reg, I2C_MEMADD_SIZE_16BIT,
                         (uint8_t *)data, words * 2U, 20U + words * 2U / 5U) != HAL_OK) {
        return -1;
    }
    for (uint16_t i = 0; i < words; ++i) {
        data[i] = (uint16_t)__REV16(data[i]);
    }
    return 0;
}

int MLX90641_I2CWrite(uint8_t address, uint16_t reg, uint16_t value)
{
    uint8_t data[] = {(uint8_t)(value >> 8), (uint8_t)value};
    return HAL_I2C_Mem_Write(&hi2c1, address << 1, reg, I2C_MEMADD_SIZE_16BIT,
                             data, sizeof(data), 50) == HAL_OK ? 0 : -1;
}

int MLX90641_I2CGeneralReset(void)
{
    uint8_t reset_command = 0x06;
    return HAL_I2C_Master_Transmit(&hi2c1, 0, &reset_command, 1, 50) == HAL_OK ? 0 : -1;
}

static TestState init_mlx90641(void)
{
    int code = MLX90641_DumpEE(MLX90641_ADDR, eeprom);
    sensor_test.calibration_code = code;
    // The vendor decoder returns -9 for a corrected single-bit error.
    if (code != 0 && code != -9) {
        return code == -1 ? TEST_BUS_ERROR : TEST_BAD_CALIBRATION;
    }
    code = MLX90641_ExtractParameters(eeprom, &calibration);
    if (code != 0) {
        sensor_test.calibration_code = code;
        return TEST_BAD_CALIBRATION;
    }
    if (!(calibration.emissivityEE > 0 && calibration.emissivityEE <= 1) ||
        calibration.kVdd == 0 || calibration.KtPTAT == 0 || calibration.gainEE == 0) {
        return TEST_BAD_CALIBRATION;
    }

    uint16_t control;
    if (MLX90641_I2CRead(MLX90641_ADDR, MLX90641_CONTROL, 1, &control) != 0) {
        return TEST_BUS_ERROR;
    }
    // Use TV mode, alternating subpages, continuous updates and a 2 Hz refresh rate.
    control = (control & ~0x13FCU) | 0x0101U;
    return MLX90641_I2CWrite(MLX90641_ADDR, MLX90641_CONTROL, control) == 0
           ? TEST_WAITING_SUBPAGES : TEST_BUS_ERROR;
}

static TestState read_mlx90641(void)
{
    // The vendor API leaves the auxiliary RAM untouched when it fails validation.
    frame[192] = 0x7FFF;
    frame_start = HAL_GetTick();
    frame_pending = 1;
    int subpage = MLX90641_GetFrameData(MLX90641_ADDR, frame);
    frame_pending = 0;
    if (subpage == -1) {
        return HAL_GetTick() - frame_start >= MLX90641_FRAME_MS
               ? TEST_FRAME_TIMEOUT : TEST_BUS_ERROR;
    }
    if (subpage < 0 || frame[192] == 0x7FFF) {
        return TEST_BAD_DATA;
    }

    sensor_test.subpage = (uint32_t)subpage;
    sensor_test.subpages_seen |= 1U << subpage;
    if (sensor_test.subpages_seen != 3U) {
        return TEST_WAITING_SUBPAGES;
    }

    float ambient = MLX90641_GetTa(frame, &calibration);
    float vdd = MLX90641_GetVdd(frame, &calibration);
    MLX90641_CalculateTo(frame, &calibration, calibration.emissivityEE,
                         ambient - 5.0f, temperatures);
    MLX90641_BadPixelsCorrection(calibration.brokenPixel, temperatures);
    if (!isfinite(ambient) || !isfinite(vdd)) {
        return TEST_BAD_DATA;
    }

    float min = temperatures[0];
    float max = temperatures[0];
    for (unsigned i = 0; i < 192; ++i) {
        if (!isfinite(temperatures[i])) {
            return TEST_BAD_DATA;
        }
        if (temperatures[i] < min) min = temperatures[i];
        if (temperatures[i] > max) max = temperatures[i];
    }
    for (unsigned row = 0; row < 12; ++row) {
        for (unsigned col = 0; col < 16; ++col) {
            sensor_test.pixels_c[row][col] = temperatures[row * 16 + col];
        }
    }
    sensor_test.ambient_c = ambient;
    sensor_test.object_c = temperatures[6 * 16 + 8];
    sensor_test.min_c = min;
    sensor_test.max_c = max;
    sensor_test.sensor_vdd = vdd;
    return TEST_OK;
}

static TestState read_sensor(void)
{
    if (sensor_test.address == MLX90641_ADDR) {
        return read_mlx90641();
    }

    float ambient, object;
    TestState state = read_mlx90614(0x06, &ambient);
    if (state == TEST_OK) {
        state = read_mlx90614(0x07, &object);
    }
    if (state == TEST_OK) {
        sensor_test.ambient_c = ambient;
        sensor_test.object_c = object;
        HAL_Delay(250);
    }
    return state;
}

void SensorTest_Run(void)
{
    static uint8_t initialized;
    TestState state = TEST_OK;
    if (!initialized) {
        initialized = 1;
        HAL_Delay(300);
    }

    if (sensor_test.address == 0) {
        sensor_test.state = TEST_PROBING;
        if (init_bus() != HAL_OK || !sensor_test.scl || !sensor_test.sda) {
            state = TEST_BUS_ERROR;
        } else if (HAL_I2C_IsDeviceReady(&hi2c1, MLX90641_ADDR << 1, 1, 20) == HAL_OK) {
            sensor_test.address = MLX90641_ADDR;
            sensor_test.subpages_seen = 0;
            state = init_mlx90641();
        } else if (HAL_I2C_IsDeviceReady(&hi2c1, MLX90614_ADDR << 1, 1, 20) == HAL_OK) {
            sensor_test.address = MLX90614_ADDR;
        } else {
            state = TEST_NO_SENSOR;
        }
    }

    if (state == TEST_OK || state == TEST_WAITING_SUBPAGES) {
        state = read_sensor();
    }

    sensor_test.state = state;
    if (state == TEST_OK) {
        ++sensor_test.samples;
        HAL_GPIO_TogglePin(HEARTBEAT_GPIO_Port, HEARTBEAT_Pin);
        RN4871_Publish(sensor_test.samples, sensor_test.ambient_c, sensor_test.object_c,
                       sensor_test.address == MLX90641_ADDR ? temperatures : NULL);
    } else if (state != TEST_WAITING_SUBPAGES) {
        ++sensor_test.errors;
        sensor_test.hal_error = HAL_I2C_GetError(&hi2c1);
        read_bus_levels();
        sensor_test.address = 0;
        HAL_GPIO_WritePin(HEARTBEAT_GPIO_Port, HEARTBEAT_Pin, GPIO_PIN_RESET);
        HAL_Delay(500);
    }
}
