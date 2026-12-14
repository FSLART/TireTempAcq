#include "main.h"

#define ARRAY_ADDRESS (0x60U << 1)
#define EEPROM_ADDRESS (0x50U << 1)
#define FRAME_PERIOD_MS 250U
#define PIXEL_COUNT 64U
#define FRAME_WORDS (PIXEL_COUNT + 2U)

enum {
    PROBING = 0,
    NO_SENSOR = 1,
    SAMPLE_READY = 3,
    BUS_ERROR = 4,
    BAD_CALIBRATION = 7,
};

// This layout is read over SWD by the Python viewer.
volatile struct {
    uint32_t magic, sequence, state, samples, errors;
    uint8_t calibration[256];
    uint16_t frame[FRAME_WORDS];
} mlx90620_probe;

static I2C_HandleTypeDef bus = {
    .Instance = I2C1,
    .Init = {
        .ClockSpeed = 100000,
        .DutyCycle = I2C_DUTYCYCLE_2,
        .AddressingMode = I2C_ADDRESSINGMODE_7BIT,
    },
};
static uint8_t calibration[256];
static uint16_t frame[FRAME_WORDS];

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void I2C1_EV_IRQHandler(void)
{
    HAL_I2C_EV_IRQHandler(&bus);
}

void I2C1_ER_IRQHandler(void)
{
    HAL_I2C_ER_IRQHandler(&bus);
}

static void reset_bus(void)
{
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    HAL_I2C_DeInit(&bus);
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    HAL_I2C_Init(&bus);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
}

static int wait_transaction(void)
{
    uint32_t start = HAL_GetTick();
    while (HAL_I2C_GetState(&bus) != HAL_I2C_STATE_READY) {
        if (HAL_GetTick() - start >= 35U) {
            return 0;
        }
    }
    return HAL_I2C_GetError(&bus) == HAL_I2C_ERROR_NONE;
}

static int read_words(uint8_t start, uint8_t count, uint16_t *output)
{
    static uint8_t command[4];
    command[0] = 0x02;
    command[1] = start;
    command[2] = 1;
    command[3] = count;
    HAL_Delay(1);
    return HAL_I2C_Master_Seq_Transmit_IT(&bus, ARRAY_ADDRESS, command, sizeof command,
                                          I2C_FIRST_FRAME) == HAL_OK
           && wait_transaction()
           && HAL_I2C_Master_Seq_Receive_IT(&bus, ARRAY_ADDRESS, (uint8_t *)output,
                                             2U * count, I2C_LAST_FRAME) == HAL_OK
           && wait_transaction();
}

static HAL_StatusTypeDef write_register(uint8_t command, uint16_t value, uint8_t check)
{
    uint8_t low = (uint8_t)value, high = (uint8_t)(value >> 8);
    uint8_t bytes[] = {command, (uint8_t)(low - check), low, (uint8_t)(high - check), high};
    return HAL_I2C_Master_Transmit(&bus, ARRAY_ADDRESS, bytes, sizeof bytes, 25);
}

static uint32_t start_sensor(void)
{
    if (HAL_I2C_IsDeviceReady(&bus, ARRAY_ADDRESS, 1, 20) != HAL_OK) {
        return NO_SENSOR;
    }
    if (HAL_I2C_Mem_Read(&bus, EEPROM_ADDRESS, 0, I2C_MEMADD_SIZE_8BIT,
                          calibration, sizeof calibration, 150) != HAL_OK) {
        return BUS_ERROR;
    }

    uint8_t trim = calibration[0xF7];
    uint16_t config = (uint16_t)(calibration[0xF5] | (calibration[0xF6] << 8));
    if (trim > 0x7F || config == 0xFFFF || config == 0 || calibration[0xD9] > 31
        || calibration[0xE2] > 63 || calibration[0xE3] > 63) {
        return BAD_CALIBRATION;
    }

    // Load the factory trim and ADC settings into volatile registers, with 4 Hz IR refresh.
    config = (config & ~0x00CFU) | 0x040CU;
    if (write_register(0x04, trim, 0xAA) != HAL_OK
        || write_register(0x03, config, 0x55) != HAL_OK) {
        return BUS_ERROR;
    }
    // Wait for the first IR and package temperature readings at their configured rates.
    HAL_Delay(500);
    return SAMPLE_READY;
}

static void publish(uint32_t state)
{
    ++mlx90620_probe.sequence;
    __DMB();
    mlx90620_probe.state = state;
    if (state == SAMPLE_READY) {
        for (unsigned i = 0; i < sizeof calibration; ++i) {
            mlx90620_probe.calibration[i] = calibration[i];
        }
        for (unsigned i = 0; i < FRAME_WORDS; ++i) {
            mlx90620_probe.frame[i] = frame[i];
        }
        ++mlx90620_probe.samples;
    } else {
        ++mlx90620_probe.errors;
    }
    __DMB();
    ++mlx90620_probe.sequence;
}

int main(void)
{
    HAL_Init();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {
        .Pin = GPIO_PIN_6 | GPIO_PIN_7,
        .Mode = GPIO_MODE_AF_OD,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH,
    };
    HAL_GPIO_Init(GPIOB, &gpio);
    mlx90620_probe.state = PROBING;
    mlx90620_probe.magic = 0x4D4C5831U;
    HAL_Delay(50);

    for (;;) {
        reset_bus();
        uint32_t state = start_sensor();
        while (state == SAMPLE_READY) {
            uint32_t start = HAL_GetTick();
            if (!read_words(0x00, PIXEL_COUNT, frame)
                || !read_words(0x90, 2, frame + PIXEL_COUNT)) {
                state = BUS_ERROR;
                break;
            }
            publish(SAMPLE_READY);
            uint32_t elapsed = HAL_GetTick() - start;
            if (elapsed < FRAME_PERIOD_MS) {
                HAL_Delay(FRAME_PERIOD_MS - elapsed);
            }
        }
        publish(state);
        HAL_Delay(500);
    }
}
