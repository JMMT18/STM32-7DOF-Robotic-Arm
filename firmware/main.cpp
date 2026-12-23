#include "stm32f7xx.h"
#include <stdint.h>
#include <string.h>
#include <math.h>

// =============================================================================
// PARÁMETROS GENERALES Y HARDWARE
// =============================================================================
#define USART_BAUDRATE          115200U
#define SYSTICK_FREQUENCY       1000U
#define RX_BUFFER_SIZE          128U

#define OLED_I2C_ADDR           0x78U
#define OLED_WIDTH              128U
#define OLED_HEIGHT             64U

#define NUM_SERVOS              7U          // Q1..Q6 (Brazo) + Q7 (Garra en PE13)
#define SERVO_CENTER_US         1500U
#define SERVO_PERIOD_US         20000U      // 20 ms = 50 Hz
#define SERVO_MIN_US            500U
#define SERVO_MAX_US            2500U

// Buffer gráfico para la pantalla OLED (1024 bytes)
static uint8_t oled_buffer[OLED_WIDTH * (OLED_HEIGHT / 8U)];

// Variables globales de tiempo y recepción UART
volatile uint32_t systick_ms = 0U;
char rx_isr_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_isr_index = 0U;
char cmd_process_buffer[RX_BUFFER_SIZE];
volatile uint8_t flag_comando_listo = 0U;

// Estados emocionales de la cara
typedef enum {
    EMOTION_HAPPY = 0,
    EMOTION_NEUTRAL,
    EMOTION_SAD,
    EMOTION_SURPRISED,
    EMOTION_WINK
} Emotion_t;

typedef enum {
    MODE_AUTO = 0,
    MODE_MANUAL
} EyeMode_t;

static EyeMode_t eye_mode = MODE_AUTO;
static Emotion_t current_emotion = EMOTION_HAPPY;

// Punteros directos a los registros CCR de los 7 servomotores
static volatile uint32_t *const servo_ccr[NUM_SERVOS] = {
    &(TIM2->CCR1), // Q1 -> PA0  (TIM2_CH1 - Base)
    &(TIM3->CCR1), // Q2 -> PA6  (TIM3_CH1 - Hombro)
    &(TIM4->CCR3), // Q3 -> PD14 (TIM4_CH3 - Codo)
    &(TIM4->CCR4), // Q4 -> PD15 (TIM4_CH4 - Muneca Pitch)
    &(TIM1->CCR1), // Q5 -> PE9  (TIM1_CH1 - Muneca Roll)
    &(TIM1->CCR2), // Q6 -> PE11 (TIM1_CH2 - Muneca Yaw)
    &(TIM1->CCR3)  // Q7 -> PE13 (TIM1_CH3 - Garra / Gripper)
};

// =============================================================================
// PROTOTIPOS DE FUNCIONES
// =============================================================================
void SysTick_Init(void);
void GPIO_Init_System(void);
void USART2_Init_System(void);
void PWM_Servos_Init(void);

uint32_t Get_PCLK1_Frequency(void);
uint32_t Get_PCLK2_Frequency(void);
uint32_t Get_APB1_Timer_Clock(void);
uint32_t Get_APB2_Timer_Clock(void);

void USART2_SendChar(char c);
void USART2_SendString(const char *str);
void USART2_SendUint(uint32_t val);
void Process_Serial_Command(char *str);

void OLED_Init(void);
void OLED_ClearBuffer(void);
void OLED_DrawPixel(int16_t x, int16_t y, uint8_t color);
void OLED_FillRoundRect_Fast(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint8_t color);
void OLED_DrawMouth(int16_t cx, int16_t cy, float curve, float open_factor, float width);
void OLED_Render_Burst(void);

void Face_Init(void);
void Face_SetEmotion(Emotion_t emo);
void Face_Update_Animation(uint32_t dt_ms);
void Face_Trigger_Blink(void);
void Face_Set_Look(float target_x, float target_y);

// =============================================================================
// CONTROLADOR I2C DE ALTA VELOCIDAD (PB8/PB9)
// =============================================================================
static inline void OLED_I2C_Delay(void)
{
    __asm volatile(
        "nop\n\t nop\n\t nop\n\t nop\n\t"
        "nop\n\t nop\n\t nop\n\t nop\n\t"
    );
}

static inline void OLED_SCL_High(void) { GPIOB->BSRR = (1U << 8); OLED_I2C_Delay(); }
static inline void OLED_SCL_Low(void)  { GPIOB->BSRR = (1U << (8 + 16)); OLED_I2C_Delay(); }
static inline void OLED_SDA_High(void) { GPIOB->BSRR = (1U << 9); OLED_I2C_Delay(); }
static inline void OLED_SDA_Low(void)  { GPIOB->BSRR = (1U << (9 + 16)); OLED_I2C_Delay(); }

static inline void OLED_I2C_Start(void)
{
    OLED_SDA_High(); OLED_SCL_High();
    OLED_SDA_Low();  OLED_SCL_Low();
}

static inline void OLED_I2C_Stop(void)
{
    OLED_SDA_Low();  OLED_SCL_High();
    OLED_SDA_High();
}

static inline void OLED_I2C_WriteByte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8; i++)
    {
        if (byte & 0x80U) {
            GPIOB->BSRR = (1U << 9);
        } else {
            GPIOB->BSRR = (1U << (9 + 16));
        }
        OLED_I2C_Delay();
        GPIOB->BSRR = (1U << 8);
        OLED_I2C_Delay();
        byte <<= 1;
        GPIOB->BSRR = (1U << (8 + 16));
    }
    GPIOB->BSRR = (1U << 9);
    OLED_I2C_Delay();
    GPIOB->BSRR = (1U << 8);
    OLED_I2C_Delay();
    GPIOB->BSRR = (1U << (8 + 16));
}

static void OLED_WriteCmd(uint8_t cmd)
{
    OLED_I2C_Start();
    OLED_I2C_WriteByte(OLED_I2C_ADDR);
    OLED_I2C_WriteByte(0x00U);
    OLED_I2C_WriteByte(cmd);
    OLED_I2C_Stop();
}

static void OLED_WriteCmd2(uint8_t cmd1, uint8_t cmd2)
{
    OLED_I2C_Start();
    OLED_I2C_WriteByte(OLED_I2C_ADDR);
    OLED_I2C_WriteByte(0x00U);
    OLED_I2C_WriteByte(cmd1);
    OLED_I2C_WriteByte(cmd2);
    OLED_I2C_Stop();
}

void OLED_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;

    GPIOB->MODER   &= ~((3U << (8 * 2)) | (3U << (9 * 2)));
    GPIOB->MODER   |=  ((1U << (8 * 2)) | (1U << (9 * 2)));
    GPIOB->OTYPER  &= ~(1U << 8);                             // PB8 Push-Pull
    GPIOB->OTYPER  |=  (1U << 9);                             // PB9 Open-Drain
    GPIOB->OSPEEDR |=  ((3U << (8 * 2)) | (3U << (9 * 2)));   // High Speed
    GPIOB->PUPDR   &= ~((3U << (8 * 2)) | (3U << (9 * 2)));
    GPIOB->PUPDR   |=  ((1U << (8 * 2)) | (1U << (9 * 2)));

    OLED_SDA_High();
    for (uint8_t i = 0; i < 9; i++)
    {
        OLED_SCL_Low();
        OLED_SCL_High();
    }
    OLED_I2C_Stop();

    OLED_WriteCmd(0xAE);
    OLED_WriteCmd2(0xD5, 0xF0);
    OLED_WriteCmd2(0xA8, 0x3F);
    OLED_WriteCmd2(0xD3, 0x00);
    OLED_WriteCmd(0x40);
    OLED_WriteCmd2(0x8D, 0x14);
    OLED_WriteCmd2(0x20, 0x00);
    OLED_WriteCmd(0xA1);
    OLED_WriteCmd(0xC8);
    OLED_WriteCmd2(0xDA, 0x12);
    OLED_WriteCmd2(0x81, 0xCF);
    OLED_WriteCmd2(0xD9, 0xF1);
    OLED_WriteCmd2(0xDB, 0x40);
    OLED_WriteCmd(0xA4);
    OLED_WriteCmd(0xA6);
    OLED_WriteCmd(0xAF);

    OLED_ClearBuffer();
    OLED_Render_Burst();
}

// =============================================================================
// PRIMITIVAS GRÁFICAS DEL FRAMEBUFFER
// =============================================================================
void OLED_ClearBuffer(void)
{
    memset(oled_buffer, 0, sizeof(oled_buffer));
}

void OLED_DrawPixel(int16_t x, int16_t y, uint8_t color)
{
    if (x < 0 || x >= (int16_t)OLED_WIDTH || y < 0 || y >= (int16_t)OLED_HEIGHT)
    {
        return;
    }
    uint16_t index = (uint16_t)x + (((uint16_t)y >> 3) * OLED_WIDTH);
    if (color) {
        oled_buffer[index] |= (1U << (y & 7));
    } else {
        oled_buffer[index] &= ~(1U << (y & 7));
    }
}

static const uint8_t rad8_lookup[8] = { 8, 4, 3, 2, 1, 1, 0, 0 };
static const uint8_t rad4_lookup[4] = { 4, 1, 1, 0 };

void OLED_FillRoundRect_Fast(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint8_t color)
{
    if (w <= 0 || h <= 0) return;

    for (int16_t j = 0; j < h; j++)
    {
        int16_t dx = 0;
        if (r == 8)
        {
            if (j < 8)                 dx = rad8_lookup[j];
            else if (j >= (h - 8))     dx = rad8_lookup[h - 1 - j];
        }
        else if (r == 4)
        {
            if (j < 4)                 dx = rad4_lookup[j];
            else if (j >= (h - 4))     dx = rad4_lookup[h - 1 - j];
        }

        int16_t row_y = y + j;
        int16_t start_x = x + dx;
        int16_t end_x = x + w - dx;

        for (int16_t col_x = start_x; col_x < end_x; col_x++)
        {
            OLED_DrawPixel(col_x, row_y, color);
        }
    }
}

void OLED_DrawMouth(int16_t cx, int16_t cy, float curve, float open_factor, float width)
{
    int16_t hw = (int16_t)(width * 0.5f);
    if (hw < 4) hw = 4;

    if (open_factor > 0.35f)
    {
        int16_t rx = hw;
        int16_t ry = (int16_t)(hw * open_factor * 1.15f);
        if (ry > 9) ry = 9;
        if (ry < 4) ry = 4;

        OLED_FillRoundRect_Fast(cx - rx, cy - ry, rx * 2, ry * 2, 4, 1);
        if (rx > 3 && ry > 3)
        {
            OLED_FillRoundRect_Fast(cx - rx + 2, cy - ry + 2, (rx - 2) * 2, (ry - 2) * 2, 2, 0);
        }
    }
    else
    {
        float inv_hw2 = 1.0f / (float)(hw * hw);
        float amp = 5.5f * curve;

        for (int16_t dx = -hw; dx <= hw; dx++)
        {
            float u2 = (float)(dx * dx) * inv_hw2;
            float dy = amp * (1.0f - u2);
            int16_t py = cy + (int16_t)roundf(dy);
            int16_t px = cx + dx;

            OLED_DrawPixel(px, py, 1);
            OLED_DrawPixel(px, py + 1, 1);
        }

        if (curve > 0.35f)
        {
            OLED_DrawPixel(cx - hw, cy - 1, 1);
            OLED_DrawPixel(cx - hw - 1, cy - 2, 1);
            OLED_DrawPixel(cx + hw, cy - 1, 1);
            OLED_DrawPixel(cx + hw + 1, cy - 2, 1);
        }
        else if (curve < -0.35f)
        {
            OLED_DrawPixel(cx - hw, cy + 1, 1);
            OLED_DrawPixel(cx - hw - 1, cy + 2, 1);
            OLED_DrawPixel(cx + hw, cy + 1, 1);
            OLED_DrawPixel(cx + hw + 1, cy + 2, 1);
        }
    }
}

void OLED_Render_Burst(void)
{
    OLED_I2C_Start();
    OLED_I2C_WriteByte(OLED_I2C_ADDR);
    OLED_I2C_WriteByte(0x00U);
    OLED_I2C_WriteByte(0x21U); OLED_I2C_WriteByte(0U); OLED_I2C_WriteByte(127U);
    OLED_I2C_WriteByte(0x22U); OLED_I2C_WriteByte(0U); OLED_I2C_WriteByte(7U);
    OLED_I2C_Stop();

    OLED_I2C_Start();
    OLED_I2C_WriteByte(OLED_I2C_ADDR);
    OLED_I2C_WriteByte(0x40U);
    for (uint16_t i = 0; i < 1024U; i++)
    {
        OLED_I2C_WriteByte(oled_buffer[i]);
    }
    OLED_I2C_Stop();
}

// =============================================================================
// MOTOR DE ANIMACIÓN FACIAL
// =============================================================================
#define EYE_BASE_WIDTH      32
#define EYE_BASE_HEIGHT     32
#define EYE_CORNER_RAD       8
#define PUPIL_WIDTH         14
#define PUPIL_HEIGHT        18

#define LEFT_EYE_CENTER_X   38
#define RIGHT_EYE_CENTER_X  90
#define EYE_CENTER_Y        22

#define MOUTH_CENTER_X      64
#define MOUTH_CENTER_Y      51

static float current_left_h   = (float)EYE_BASE_HEIGHT;
static float current_right_h  = (float)EYE_BASE_HEIGHT;
static float target_eye_h     = (float)EYE_BASE_HEIGHT;

static float current_pupil_x  = 0.0f;
static float target_pupil_x   = 0.0f;
static float current_pupil_y  = 0.0f;
static float target_pupil_y   = 0.0f;

static float current_mouth_curve  = 1.0f;
static float target_mouth_curve   = 1.0f;
static float current_mouth_open   = 0.0f;
static float target_mouth_open    = 0.0f;
static float current_mouth_w      = 26.0f;
static float target_mouth_w       = 26.0f;

static uint8_t blink_phase    = 0U;
static uint8_t is_winking     = 0U;
static uint32_t t_last_blink  = 0U;
static uint32_t t_last_action = 0U;
static uint8_t auto_step      = 0U;

void Face_Init(void)
{
    current_left_h  = (float)EYE_BASE_HEIGHT;
    current_right_h = (float)EYE_BASE_HEIGHT;
    target_eye_h    = (float)EYE_BASE_HEIGHT;
    current_pupil_x = 0.0f;
    target_pupil_x  = 0.0f;
    current_pupil_y = 0.0f;
    target_pupil_y  = 0.0f;

    blink_phase     = 0U;
    is_winking      = 0U;
    auto_step       = 0U;
    t_last_blink    = systick_ms;
    t_last_action   = systick_ms;

    Face_SetEmotion(EMOTION_HAPPY);
}

void Face_SetEmotion(Emotion_t emo)
{
    current_emotion = emo;
    is_winking = 0U;

    switch (emo)
    {
        case EMOTION_HAPPY:
            target_eye_h       = (float)EYE_BASE_HEIGHT;
            target_mouth_curve = 1.0f;
            target_mouth_open  = 0.0f;
            target_mouth_w     = 26.0f;
            target_pupil_y     = 0.0f;
            break;

        case EMOTION_NEUTRAL:
            target_eye_h       = (float)EYE_BASE_HEIGHT;
            target_mouth_curve = 0.0f;
            target_mouth_open  = 0.0f;
            target_mouth_w     = 20.0f;
            target_pupil_y     = 0.0f;
            break;

        case EMOTION_SAD:
            target_eye_h       = 24.0f;
            target_mouth_curve = -1.0f;
            target_mouth_open  = 0.0f;
            target_mouth_w     = 22.0f;
            target_pupil_y     = 2.0f;
            break;

        case EMOTION_SURPRISED:
            target_eye_h       = 35.0f;
            target_mouth_curve = 0.0f;
            target_mouth_open  = 0.9f;
            target_mouth_w     = 14.0f;
            target_pupil_y     = 0.0f;
            break;

        case EMOTION_WINK:
            target_eye_h       = (float)EYE_BASE_HEIGHT;
            target_mouth_curve = 1.0f;
            target_mouth_open  = 0.0f;
            target_mouth_w     = 26.0f;
            is_winking         = 1U;
            break;
    }
}

void Face_Trigger_Blink(void)
{
    if (blink_phase == 0U) { blink_phase = 1U; }
}

void Face_Set_Look(float target_x, float target_y)
{
    if (target_x > 7.0f)   target_x = 7.0f;
    if (target_x < -7.0f)  target_x = -7.0f;
    if (target_y > 4.0f)   target_y = 4.0f;
    if (target_y < -4.0f)  target_y = -4.0f;

    target_pupil_x = target_x;
    target_pupil_y = target_y;
}

static void Face_DrawSingleEye(int16_t cx, int16_t cy, float h, float px_offset, float py_offset)
{
    int16_t eye_h = (int16_t)h;
    if (eye_h < 2) eye_h = 2;

    int16_t eye_x = cx - (EYE_BASE_WIDTH / 2);
    int16_t eye_y = cy - (eye_h / 2);

    if (eye_h <= 6)
    {
        OLED_FillRoundRect_Fast(eye_x, eye_y, EYE_BASE_WIDTH, eye_h, 0, 1);
        return;
    }

    OLED_FillRoundRect_Fast(eye_x, eye_y, EYE_BASE_WIDTH, eye_h, EYE_CORNER_RAD, 1);

    int16_t ph = PUPIL_HEIGHT;
    if (ph > (eye_h - 6)) ph = eye_h - 6;

    if (ph >= 6)
    {
        int16_t pupil_w = (current_emotion == EMOTION_SURPRISED) ? 10 : PUPIL_WIDTH;
        int16_t px = cx + (int16_t)roundf(px_offset) - (pupil_w / 2);
        int16_t py = cy + (int16_t)roundf(py_offset) - (ph / 2);

        OLED_FillRoundRect_Fast(px, py, pupil_w, ph, 4, 0);

        if (ph >= 12)
        {
            OLED_FillRoundRect_Fast(px + 2, py + 2, 3, 3, 0, 1);
            OLED_DrawPixel(px + pupil_w - 3, py + ph - 4, 1);
        }
    }
}

void Face_Update_Animation(uint32_t dt_ms)
{
    float dt = (float)dt_ms;

    if (blink_phase == 1U)
    {
        current_left_h -= 0.60f * dt;
        if (!is_winking) current_right_h -= 0.60f * dt;

        if (current_left_h <= 2.0f)
        {
            current_left_h = 2.0f;
            if (!is_winking) current_right_h = 2.0f;
            blink_phase = 2U;
        }
    }
    else if (blink_phase == 2U)
    {
        current_left_h += 0.60f * dt;
        if (!is_winking) current_right_h += 0.60f * dt;

        if (current_left_h >= target_eye_h)
        {
            current_left_h = target_eye_h;
            current_right_h = target_eye_h;
            blink_phase = 0U;
            if (is_winking) is_winking = 0U;
        }
    }
    else
    {
        current_left_h  += (target_eye_h - current_left_h)  * (0.010f * dt);
        current_right_h += (target_eye_h - current_right_h) * (0.010f * dt);
    }

    float k_pupil = 0.008f * dt;
    if (k_pupil > 0.20f) k_pupil = 0.20f;
    current_pupil_x += (target_pupil_x - current_pupil_x) * k_pupil;
    current_pupil_y += (target_pupil_y - current_pupil_y) * k_pupil;

    float k_mouth = 0.009f * dt;
    if (k_mouth > 0.25f) k_mouth = 0.25f;
    current_mouth_curve += (target_mouth_curve - current_mouth_curve) * k_mouth;
    current_mouth_open  += (target_mouth_open  - current_mouth_open)  * k_mouth;
    current_mouth_w     += (target_mouth_w     - current_mouth_w)     * k_mouth;

    if (eye_mode == MODE_AUTO)
    {
        if ((systick_ms - t_last_blink) >= 3200U)
        {
            t_last_blink = systick_ms;
            Face_Trigger_Blink();
        }

        if ((systick_ms - t_last_action) >= 2500U)
        {
            t_last_action = systick_ms;
            auto_step = (auto_step + 1U) % 8U;

            switch (auto_step)
            {
                case 0: Face_SetEmotion(EMOTION_HAPPY); Face_Set_Look(0.0f, 0.0f); break;
                case 1: Face_Set_Look(-6.0f, -1.0f); break;
                case 2: Face_Set_Look(0.0f, 0.0f); break;
                case 3: Face_SetEmotion(EMOTION_SURPRISED); Face_Set_Look(0.0f, -2.0f); break;
                case 4: Face_SetEmotion(EMOTION_HAPPY); Face_Set_Look(6.0f, 0.0f); break;
                case 5: Face_SetEmotion(EMOTION_WINK); Face_Trigger_Blink(); break;
                case 6: Face_SetEmotion(EMOTION_NEUTRAL); Face_Set_Look(0.0f, 1.0f); break;
                case 7: Face_SetEmotion(EMOTION_HAPPY); Face_Set_Look(0.0f, 0.0f); break;
                default: break;
            }
        }
    }

    OLED_ClearBuffer();
    Face_DrawSingleEye(LEFT_EYE_CENTER_X, EYE_CENTER_Y, current_left_h, current_pupil_x, current_pupil_y);
    Face_DrawSingleEye(RIGHT_EYE_CENTER_X, EYE_CENTER_Y, current_right_h, current_pupil_x, current_pupil_y);
    OLED_DrawMouth(MOUTH_CENTER_X, MOUTH_CENTER_Y, current_mouth_curve, current_mouth_open, current_mouth_w);
    OLED_Render_Burst();
}

// =============================================================================
// INICIALIZACIÓN PWM PARA 7 SERVOMOTORES (1 MHz BASE TICK @ 50 Hz)
// =============================================================================
void PWM_Servos_Init(void)
{
    // --- TIM2_CH1 (PA0 -> Q1) ---
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    TIM2->CR1 = 0U;
    TIM2->PSC = (Get_APB1_Timer_Clock() / 1000000U) - 1U;
    TIM2->ARR = SERVO_PERIOD_US - 1U;
    TIM2->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM2->CCR1 = SERVO_CENTER_US;
    TIM2->CCER = TIM_CCER_CC1E;
    TIM2->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
    TIM2->EGR |= TIM_EGR_UG;

    // --- TIM3_CH1 (PA6 -> Q2) ---
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;
    TIM3->CR1 = 0U;
    TIM3->PSC = (Get_APB1_Timer_Clock() / 1000000U) - 1U;
    TIM3->ARR = SERVO_PERIOD_US - 1U;
    TIM3->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM3->CCR1 = SERVO_CENTER_US;
    TIM3->CCER = TIM_CCER_CC1E;
    TIM3->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
    TIM3->EGR |= TIM_EGR_UG;

    // --- TIM4_CH3 (PD14 -> Q3) y TIM4_CH4 (PD15 -> Q4) ---
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    TIM4->CR1 = 0U;
    TIM4->PSC = (Get_APB1_Timer_Clock() / 1000000U) - 1U;
    TIM4->ARR = SERVO_PERIOD_US - 1U;
    TIM4->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE |
                  (6U << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
    TIM4->CCR3 = SERVO_CENTER_US;
    TIM4->CCR4 = SERVO_CENTER_US;
    TIM4->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM4->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
    TIM4->EGR |= TIM_EGR_UG;

    // --- TIM1_CH1 (PE9 -> Q5), TIM1_CH2 (PE11 -> Q6), TIM1_CH3 (PE13 -> Q7 Garra) ---
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    TIM1->CR1 = 0U;
    TIM1->PSC = (Get_APB2_Timer_Clock() / 1000000U) - 1U;
    TIM1->ARR = SERVO_PERIOD_US - 1U;
    TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                  (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
    TIM1->CCR1 = SERVO_CENTER_US;
    TIM1->CCR2 = SERVO_CENTER_US;
    TIM1->CCR3 = SERVO_CENTER_US;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM1->BDTR |= TIM_BDTR_MOE;
    TIM1->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
    TIM1->EGR |= TIM_EGR_UG;
}

// =============================================================================
// PARSEO DE COMANDOS SERIALES (7 SERVOS + EXPRESIONES)
// =============================================================================
void Process_Serial_Command(char *str)
{
    // 1. Trama de servomotores: "P:1500,1500,1500,1500,1500,1500,1500"
    char *p = str;
    if (p[0] == 'P' && p[1] == ':') {
        p += 2;
    }

    uint8_t comma_count = 0U;
    for (char *chk = p; *chk != '\0'; chk++) {
        if (*chk == ',') comma_count++;
    }

    if (comma_count >= 5U && comma_count <= 6U)
    {
        uint32_t val_us[NUM_SERVOS];
        uint8_t count = 0U;

        while (*p != '\0' && count < NUM_SERVOS)
        {
            while (*p != '\0' && (*p < '0' || *p > '9')) p++;
            if (*p == '\0') break;

            uint32_t num = 0U;
            while (*p >= '0' && *p <= '9') {
                num = (num * 10U) + (uint32_t)(*p - '0');
                p++;
            }

            if (num < SERVO_MIN_US) num = SERVO_MIN_US;
            if (num > SERVO_MAX_US) num = SERVO_MAX_US;

            val_us[count++] = num;
        }

        if (count >= 6U)
        {
            for (uint8_t i = 0U; i < count; i++)
            {
                *(servo_ccr[i]) = val_us[i];
            }

            USART2_SendString("[ACK_PWM] ");
            for (uint8_t i = 0U; i < count; i++)
            {
                USART2_SendUint(val_us[i]);
                if (i < (count - 1U)) USART2_SendChar(',');
            }
            USART2_SendString("\r\n");
            return;
        }
    }

    // 2. Comandos de control facial
    char cmd = str[0];
    switch (cmd)
    {
        case '1':
        case 'f':
        case 'F':
            eye_mode = MODE_MANUAL;
            Face_SetEmotion(EMOTION_HAPPY);
            USART2_SendString("[ANIMO] Feliz :)\r\n");
            break;

        case '2':
        case 'n':
        case 'N':
            eye_mode = MODE_MANUAL;
            Face_SetEmotion(EMOTION_NEUTRAL);
            USART2_SendString("[ANIMO] Neutro :|\r\n");
            break;

        case '3':
        case 't':
        case 'T':
            eye_mode = MODE_MANUAL;
            Face_SetEmotion(EMOTION_SAD);
            USART2_SendString("[ANIMO] Triste :(\r\n");
            break;

        case '4':
        case 'o':
        case 'O':
            eye_mode = MODE_MANUAL;
            Face_SetEmotion(EMOTION_SURPRISED);
            USART2_SendString("[ANIMO] Sorprendido :O\r\n");
            break;

        case '5':
        case 'w':
        case 'W':
            eye_mode = MODE_MANUAL;
            Face_SetEmotion(EMOTION_WINK);
            Face_Trigger_Blink();
            USART2_SendString("[ANIMO] Guino ;)\r\n");
            break;

        case 'l':
        case 'L':
            eye_mode = MODE_MANUAL;
            Face_Set_Look(-6.5f, 0.0f);
            USART2_SendString("[LOOK] Mirar Izquierda\r\n");
            break;

        case 'r':
        case 'R':
            eye_mode = MODE_MANUAL;
            Face_Set_Look(6.5f, 0.0f);
            USART2_SendString("[LOOK] Mirar Derecha\r\n");
            break;

        case 'c':
        case 'C':
            eye_mode = MODE_MANUAL;
            Face_Set_Look(0.0f, 0.0f);
            USART2_SendString("[LOOK] Mirar Centro\r\n");
            break;

        case 'b':
        case 'B':
            Face_Trigger_Blink();
            USART2_SendString("[ACCION] Parpadeo\r\n");
            break;

        case 'a':
        case 'A':
            if (eye_mode == MODE_AUTO) {
                eye_mode = MODE_MANUAL;
                USART2_SendString("[MODO] Manual\r\n");
            } else {
                eye_mode = MODE_AUTO;
                t_last_action = systick_ms;
                t_last_blink = systick_ms;
                USART2_SendString("[MODO] Auto (expresiones autonomas)\r\n");
            }
            break;

        default:
            break;
    }
}

// =============================================================================
// INTERRUPCIONES Y CONFIGURACIÓN DE PINES
// =============================================================================
extern "C" void SysTick_Handler(void)
{
    systick_ms++;
}

extern "C" void USART2_IRQHandler(void)
{
    uint32_t isr_status = USART2->ISR;

    if ((isr_status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U)
    {
        USART2->ICR |= (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF);
    }

    if ((isr_status & USART_ISR_RXNE) != 0U)
    {
        char c = (char)(USART2->RDR);
        if (c == '\r' || c == '\n')
        {
            if (rx_isr_index > 0U)
            {
                rx_isr_buffer[rx_isr_index] = '\0';
                for (uint8_t i = 0U; i <= rx_isr_index; i++)
                {
                    cmd_process_buffer[i] = rx_isr_buffer[i];
                }
                flag_comando_listo = 1U;
                rx_isr_index = 0U;
            }
        }
        else
        {
            if (rx_isr_index < (RX_BUFFER_SIZE - 1U))
            {
                rx_isr_buffer[rx_isr_index++] = c;
            }
            else
            {
                rx_isr_index = 0U;
            }
        }
    }
}

void GPIO_Init_System(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN;
    (void)RCC->AHB1ENR;

    // Q1 (PA0 - TIM2_CH1 AF1) y Q2 (PA6 - TIM3_CH1 AF2)
    GPIOA->MODER   &= ~((3U << (0 * 2)) | (3U << (6 * 2)));
    GPIOA->MODER   |=  ((2U << (0 * 2)) | (2U << (6 * 2)));
    GPIOA->OSPEEDR |=  ((3U << (0 * 2)) | (3U << (6 * 2)));
    GPIOA->AFR[0]  &= ~((0xFU << (0 * 4)) | (0xFU << (6 * 4)));
    GPIOA->AFR[0]  |=  ((1U << (0 * 4))   | (2U << (6 * 4)));

    // Q3 (PD14 - TIM4_CH3 AF2) y Q4 (PD15 - TIM4_CH4 AF2)
    GPIOD->MODER   &= ~((3U << (14 * 2)) | (3U << (15 * 2)));
    GPIOD->MODER   |=  ((2U << (14 * 2)) | (2U << (15 * 2)));
    GPIOD->OSPEEDR |=  ((3U << (14 * 2)) | (3U << (15 * 2)));
    GPIOD->AFR[1]  &= ~((0xFU << ((14 - 8) * 4)) | (0xFU << ((15 - 8) * 4)));
    GPIOD->AFR[1]  |=  ((2U << ((14 - 8) * 4))   | (2U << ((15 - 8) * 4)));

    // Q5 (PE9 - TIM1_CH1 AF1), Q6 (PE11 - TIM1_CH2 AF1), Q7 (PE13 - TIM1_CH3 AF1)
    GPIOE->MODER   &= ~((3U << (9 * 2)) | (3U << (11 * 2)) | (3U << (13 * 2)));
    GPIOE->MODER   |=  ((2U << (9 * 2)) | (2U << (11 * 2)) | (2U << (13 * 2)));
    GPIOE->OSPEEDR |=  ((3U << (9 * 2)) | (3U << (11 * 2)) | (3U << (13 * 2)));
    GPIOE->AFR[1]  &= ~((0xFU << ((9 - 8) * 4)) | (0xFU << ((11 - 8) * 4)) | (0xFU << ((13 - 8) * 4)));
    GPIOE->AFR[1]  |=  ((1U << ((9 - 8) * 4))   | (1U << ((11 - 8) * 4))   | (1U << ((13 - 8) * 4)));

    // USART2 PD5 (TX) y PD6 (RX) en AF7
    GPIOD->MODER   &= ~((3U << (5 * 2)) | (3U << (6 * 2)));
    GPIOD->MODER   |=  ((2U << (5 * 2)) | (2U << (6 * 2)));
    GPIOD->PUPDR   &= ~((3U << (5 * 2)) | (3U << (6 * 2)));
    GPIOD->PUPDR   |=  (1U << (6 * 2));
    GPIOD->AFR[0]  &= ~((0xFU << (5 * 4)) | (0xFU << (6 * 4)));
    GPIOD->AFR[0]  |=  ((7U << (5 * 4))   | (7U << (6 * 4)));
}

void SysTick_Init(void)
{
    SysTick_Config(SystemCoreClock / SYSTICK_FREQUENCY);
    NVIC_SetPriority(SysTick_IRQn, 3U);
}

void USART2_Init_System(void)
{
    uint32_t pclk1 = Get_PCLK1_Frequency();
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    USART2->CR1 = 0U; USART2->CR2 = 0U; USART2->CR3 = 0U;
    USART2->BRR = (pclk1 + (USART_BAUDRATE / 2U)) / USART_BAUDRATE;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

    NVIC_SetPriority(USART2_IRQn, 0U);
    NVIC_EnableIRQ(USART2_IRQn);
}

uint32_t Get_PCLK1_Frequency(void)
{
    uint32_t p = (RCC->CFGR >> 10U) & 0x07U;
    return (p < 4U) ? SystemCoreClock : (SystemCoreClock >> (p - 3U));
}

uint32_t Get_PCLK2_Frequency(void)
{
    uint32_t p = (RCC->CFGR >> 13U) & 0x07U;
    return (p < 4U) ? SystemCoreClock : (SystemCoreClock >> (p - 3U));
}

uint32_t Get_APB1_Timer_Clock(void)
{
    return (((RCC->CFGR >> 10U) & 0x07U) >= 4U) ? (Get_PCLK1_Frequency() * 2U) : Get_PCLK1_Frequency();
}

uint32_t Get_APB2_Timer_Clock(void)
{
    return (((RCC->CFGR >> 13U) & 0x07U) >= 4U) ? (Get_PCLK2_Frequency() * 2U) : Get_PCLK2_Frequency();
}

void USART2_SendChar(char c)
{
    while ((USART2->ISR & USART_ISR_TXE) == 0U);
    USART2->TDR = (uint8_t)c;
}

void USART2_SendString(const char *str)
{
    while (*str) USART2_SendChar(*str++);
    while ((USART2->ISR & USART_ISR_TC) == 0U);
}

void USART2_SendUint(uint32_t val)
{
    char buf[12];
    uint8_t pos = 0;
    if (val == 0) { USART2_SendChar('0'); return; }
    while (val > 0) {
        buf[pos++] = (char)('0' + (val % 10));
        val /= 10;
    }
    while (pos > 0) {
        USART2_SendChar(buf[--pos]);
    }
}

// =============================================================================
// FUNCIÓN PRINCIPAL
// =============================================================================
int main(void)
{
    SystemCoreClockUpdate();

    SysTick_Init();
    GPIO_Init_System();
    USART2_Init_System();
    PWM_Servos_Init();

    USART2_SendString("\r\n========================================\r\n");
    USART2_SendString(" STM32F7: 7-DOF PWM + OLED Digital Twin\r\n");
    USART2_SendString(" Servos: PA0, PA6, PD14, PD15, PE9, PE11, PE13\r\n");
    USART2_SendString("========================================\r\n\r\n");

    uint32_t t_boot = systick_ms;
    while ((systick_ms - t_boot) < 120U);

    OLED_Init();
    Face_Init();

    uint32_t t_last_cycle = systick_ms;

    while (1)
    {
        if (flag_comando_listo == 1U)
        {
            flag_comando_listo = 0U;
            if (cmd_process_buffer[0] != '\0')
            {
                Process_Serial_Command(cmd_process_buffer);
            }
        }

        uint32_t t_now = systick_ms;
        uint32_t dt = t_now - t_last_cycle;
        if (dt >= 1U)
        {
            t_last_cycle = t_now;
            Face_Update_Animation(dt);
        }
    }
}