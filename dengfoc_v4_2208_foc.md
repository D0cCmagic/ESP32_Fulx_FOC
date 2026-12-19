# Dengfoc-V4 (M0) 2208 电机参数实测与工程规范（ESP-IDF v5.x）

本文档用于直接交给 **Antigravity**（或其他编码 Agent）创建、编译和调试 ESP-IDF 工程，完成 **Dengfoc-V4 + 2208 无刷电机（12 V 台架验证）** 的参数实测，为后续无感 FOC（闭环 I/F 强拖 → 平滑切入 → 非线性磁链观测器）提供精确的硬编码电机参数。

---

## 1. 给 Agent 的执行指令（Prompt / Task）

1. 创建一个 target 为 `esp32` 的干净 ESP-IDF v5.x 工程（不要引入 SimpleFOC 或 Arduino 兼容层）。
2. 将第 4 节的源码写入 `main/main.c`，确保 `main/CMakeLists.txt` 保持为：
   ```cmake
   idf_component_register(SRCS "main.c" INCLUDE_DIRS ".")
   ```
3. 在 `sdkconfig` / `menuconfig` 中确认：
   - **关闭** Wi-Fi 和 Bluetooth（`VIN_MEA` 接在 `ADC2_CH4`，开 Wi-Fi 会导致母线电压无法读取）。
   - 建议开启 `CONFIG_MCPWM_ISR_IRAM_SAFE=y` 与 `CONFIG_MCPWM_CTRL_FUNC_IN_IRAM=y`。
4. 若用户的 ESP-IDF 版本 `< v5.2` 且编译报 `ADC_ATTEN_DB_12` 未定义，将 `ADC_ATTEN_CFG` 改为 `ADC_ATTEN_DB_11`。
5. 执行编译检查（`idf.py set-target esp32 && idf.py build`），确认零错误零警告。

---

## 2. 硬件约束与引脚映射（Dengfoc-V4 原理图核对）

| 模块 | 原理图网络 / 器件 | ESP32 引脚 / 资源 | 换算与约束 |
| :--- | :--- | :--- | :--- |
| **主控** | `ESP32-WROOM-32-N8` | 双核 240 MHz + FPU | 调试期须关闭 Wi-Fi/BLE；上电前确认 `R11`（`IO0`）未焊死 |
| **M0 三相 PWM** | `M0_IN1/2/3` → `U9` (`FD6287`) | `GPIO32 / GPIO33 / GPIO25` | **3-PWM 模式**（芯片内置互补逻辑与死区），16 kHz 中心对齐 |
| **M1 三相 PWM** | `M1_IN1/2/3` → `U10` (`FD6287`) | `GPIO26 / GPIO27 / GPIO14` | 本程序不用 M1，**须主动拉低**，防止 `M_EN` 开启后半桥悬空 |
| **10 V 驱动使能** | `M_EN` → `U2` (`BL9342` EN) | `GPIO12` | 板载 `R71` (10 kΩ) 下拉；拉高后延时 ~20 ms 再发 PWM |
| **M0 两相电流** | `M0_CS1` / `M0_CS2` (`INA240A2PWR` ×2 + `10 mΩ`) | `GPIO39` (`ADC1_CH3`) / `GPIO36` (`ADC1_CH0`) | 增益 `50 V/V`，灵敏度 `500 mV/A`；3.3 V 供电，`ME432AXG` 偏置 ~1.65 V；正向线性上限约 **1.6 A** |
| **母线电压** | `VIN_MEA` (`R12=7.5k`, `R13=1k`, `C32=1uF`) | `GPIO13` (`ADC2_CH4`) | 分压比 **8.5**（`12 V → 1.41 V`）；**仅在 PWM 关闭且无 Wi-Fi 时读取** |

### 安全边界
- 外部可调直流电源务必设为 **12 V / 0.5 A 限流**。
- 本板**无硬件过流比较器**，完全依赖 ISR 内软件快保护（连续 3 拍超 `1.5 A` 立刻拉平 0 V 并置故障标志）。
- `Vbus` 安全窗口限定在 `9.0 V – 15.0 V`。
- 若第一步测 `Rs` 立刻触发过流保护，说明手头电机可能是低阻航模动力款 2208，**禁止**直接按 2 V / 4 V 硬激励。

---

## 3. 自动实测流程说明

程序固定运行在 **Core 1**，采用 **16 kHz MCPWM `TEZ`（波谷）中断 + `SENS` 寄存器直读 `ADC1` + 影子寄存器更新**，上电后自动执行：
1. 读取母线电压 `Vbus`（`ADC2`）并校验安全窗口。
2. 使能 `M_EN`（10 V 电源建立），对两相 `INA240` 进行 512 点静态零漂校准。
3. **两点法测 `Rs` 与 `Vdt`**：在 $\theta_e = 0$ 下分别施加 `2.0 V` 和 `4.0 V`，自动校验电流采样极性 `I_SENSE_SIGN` 与 `Ia/Ib` 符号关系（正常 `Ib ≈ -0.5 * Ia`）。
4. **8 次平均阶跃测 `Ls`**：施加 `4.0 V` 阶跃记录 128 拍，对上升沿做对数线性回归并打印前 20 拍波形。
5. **旋转模长法测 `psi_f`**：在 `30 Hz` 与 `50 Hz` 两个电频率点稳态平均，同时输出未补偿与补偿 `Vdt` 后的永磁磁链。
6. **极对数辅助核对**：慢速步进 7 个电周期并打印序号，供目视确认（云台 2208 通常为 7）。
7. 安全停机并打印可直接复制的头文件常量。

---

## 4. `main/main.c` 完整源码

```c
/**
 * Dengfoc-V4 (M0) 2208 电机参数实测工具 (ESP-IDF v5.x, ESP32)
 * 流程: Vbus/零漂校准 -> 两点法 Rs & Vdt -> 8次阶跃平均 Ls -> 30/50Hz 磁链 psi_f -> 7电周期极对数辅助核对
 * 安全前提: 12 V 限流电源设为 0.5 A，关闭 Wi-Fi/BLE，已确认 R11 (IO0) 未焊死。
 */

#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "soc/sens_struct.h"

static const char *TAG = "FOC_MEAS";

// ==================== Dengfoc-V4 硬件映射 ====================
#define PIN_M0_IN1          GPIO_NUM_32     // U9 FD6287 HIN1/LIN1# (3-PWM)
#define PIN_M0_IN2          GPIO_NUM_33     // U9 FD6287 HIN2/LIN2#
#define PIN_M0_IN3          GPIO_NUM_25     // U9 FD6287 HIN3/LIN3#
#define PIN_M1_IN1          GPIO_NUM_26     // M1 未用，拉低防 U10 悬空
#define PIN_M1_IN2          GPIO_NUM_27
#define PIN_M1_IN3          GPIO_NUM_14
#define PIN_M_EN            GPIO_NUM_12     // 使能 U2 BL9342 (10V)

#define ADC1_CH_CS1         ADC_CHANNEL_3   // GPIO39 (M0_OUT1)
#define ADC1_CH_CS2         ADC_CHANNEL_0   // GPIO36 (M0_OUT2)
#define ADC2_CH_VBUS        ADC_CHANNEL_4   // GPIO13 (VIN_MEA, 无 Wi-Fi)

// ESP-IDF < v5.2 若无 ADC_ATTEN_DB_12，改为 ADC_ATTEN_DB_11
#define ADC_ATTEN_CFG       ADC_ATTEN_DB_12

#define VBUS_DIV_RATIO      8.5f            // (7.5k + 1k) / 1k
#define I_SENSE_MV_PER_A    500.0f          // 10 mOhm * 50 V/V (INA240A2PWR)

// ==================== PWM 与安全边界 ====================
#define PWM_TIMER_RES_HZ    16000000        // 16 MHz (80 MHz / 5 整除)
#define PWM_FREQ_HZ         16000
#define PWM_PERIOD_TICKS    (PWM_TIMER_RES_HZ / PWM_FREQ_HZ)    // 1000
#define PWM_PEAK_TICKS      (PWM_PERIOD_TICKS / 2)              // 500 (中心对齐峰值)
#define PWM_TS              (1.0f / (float)PWM_FREQ_HZ)         // 62.5 us

#define DUTY_MIN            0.10f           // 预留约 3.1 us 零矢量半宽
#define DUTY_MAX            0.90f

#define VBUS_MIN_V          9.0f
#define VBUS_MAX_V          15.0f
#define I_OCP_A             1.5f            // 低于 1.6 A 正向线性上限

// 测量激励幅值 (按 2208 云台电机安全值设定；若误接低阻动力款会触发 I_OCP_A 保护)
#define V_RS_STEP1          2.0f
#define V_RS_STEP2          4.0f
#define V_LS_STEP           4.0f
#define V_PSI_30HZ          3.5f
#define V_PSI_50HZ          4.5f
#define V_PP_ALIGN          2.5f

#define LS_SAMPLES          128             // 128 * 62.5 us = 8.0 ms
#define LS_TRIALS           8
#define AVG_TICKS           8000            // 0.5 s 平均窗口

#define PI_F                3.14159265358979323846f
#define TWO_PI_F            (2.0f * PI_F)
#define SQRT3_F             1.7320508075688772935f
#define INV_SQRT3_F         (1.0f / SQRT3_F)
#define LUT_SIZE            256

// ==================== 全局状态 ====================
typedef enum {
    MODE_IDLE = 0,
    MODE_HOLD_VD,
    MODE_LS_CAPTURE,
    MODE_SPIN,
} ctrl_mode_t;

static mcpwm_timer_handle_t s_timer = NULL;
static mcpwm_cmpr_handle_t  s_cmpr[3] = {NULL};
static mcpwm_gen_handle_t   s_gen[3]  = {NULL};

static adc_oneshot_unit_handle_t s_adc1_h = NULL;
static adc_oneshot_unit_handle_t s_adc2_h = NULL;
static adc_cali_handle_t s_cali1_h = NULL;
static adc_cali_handle_t s_cali2_h = NULL;

static float s_sin_lut[LUT_SIZE + 1];
static float s_adc_k = 0.80f;               // mV / LSB
static float s_adc_b = 100.0f;              // mV
static float s_zero_raw_a = 2048.0f;
static float s_zero_raw_b = 2048.0f;
static float s_vbus_v = 12.0f;

static volatile ctrl_mode_t s_mode = MODE_IDLE;
static volatile bool  s_pwm_on   = false;
static volatile bool  s_fault    = false;
static volatile int   s_ocp_cnt  = 0;
static volatile float s_i_sign   = 1.0f;
static volatile float s_vd_cmd   = 0.0f;
static volatile float s_vq_cmd   = 0.0f;
static volatile float s_we_cmd   = 0.0f;
static volatile float s_theta    = 0.0f;

// Ls 阶跃缓冲
static float s_ls_acc[LS_SAMPLES];
static volatile int  s_ls_idx  = 0;
static volatile bool s_ls_done = false;

// 稳态均值累加
static volatile bool     s_avg_en   = false;
static volatile bool     s_avg_done = false;
static volatile uint32_t s_avg_cnt  = 0;
static volatile float    s_sum_ia = 0.0f, s_sum_ib = 0.0f;
static volatile float    s_sum_id = 0.0f, s_sum_iq = 0.0f;
static volatile float    s_sum_vd = 0.0f, s_sum_vq = 0.0f;

// ==================== 数学与快速 ADC1 ====================
static void init_sin_lut(void)
{
    for (int i = 0; i <= LUT_SIZE; i++) {
        s_sin_lut[i] = sinf((TWO_PI_F * (float)i) / (float)LUT_SIZE);
    }
}

static inline void IRAM_ATTR fast_sincosf(float theta, float *s, float *c)
{
    float idx_f = theta * ((float)LUT_SIZE / TWO_PI_F);
    int idx = ((int)idx_f) & (LUT_SIZE - 1);
    float frac = idx_f - (float)(int)idx_f;
    *s = s_sin_lut[idx] + frac * (s_sin_lut[idx + 1] - s_sin_lut[idx]);
    int cidx = (idx + (LUT_SIZE / 4)) & (LUT_SIZE - 1);
    *c = s_sin_lut[cidx] + frac * (s_sin_lut[cidx + 1] - s_sin_lut[cidx]);
}

static inline float IRAM_ATTR clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

// 经典 ESP32 直读 SAR1 寄存器 (ISR 安全，避开 adc_oneshot 互斥锁)
static inline int IRAM_ATTR adc1_read_raw_fast(adc_channel_t ch)
{
    SENS.sar_meas_start1.sar1_en_pad = (1u << (uint32_t)ch);
    SENS.sar_meas_start1.meas1_start_sar = 0;
    SENS.sar_meas_start1.meas1_start_sar = 1;
    while (!SENS.sar_meas_start1.meas1_done_sar) {
    }
    return (int)(SENS.sar_meas_start1.meas1_data_sar & 0x0FFFu);
}

// ==================== TEZ 中心点中断 (Core 1) ====================
static bool IRAM_ATTR on_timer_empty(mcpwm_timer_handle_t timer,
                                     const mcpwm_timer_event_data_t *edata,
                                     void *user_ctx)
{
    // 1. 进入中断立即连续读取两相 INA240 (ADC1)
    int raw_a = adc1_read_raw_fast(ADC1_CH_CS1);
    int raw_b = adc1_read_raw_fast(ADC1_CH_CS2);

    float scale = (s_adc_k / I_SENSE_MV_PER_A) * s_i_sign;
    float ia = ((float)raw_a - s_zero_raw_a) * scale;
    float ib = ((float)raw_b - s_zero_raw_b) * scale;
    float ic = -(ia + ib);

    // 2. 软件过流快保护 (连续 3 拍超 1.5 A 立刻拉平 0 V 并置故障标志)
    if (s_pwm_on) {
        if (fabsf(ia) > I_OCP_A || fabsf(ib) > I_OCP_A || fabsf(ic) > I_OCP_A) {
            if (++s_ocp_cnt >= 3) {
                s_fault = true;
                s_pwm_on = false;
                s_mode = MODE_IDLE;
                uint32_t half = PWM_PEAK_TICKS / 2;
                mcpwm_comparator_set_compare_value(s_cmpr[0], half);
                mcpwm_comparator_set_compare_value(s_cmpr[1], half);
                mcpwm_comparator_set_compare_value(s_cmpr[2], half);
                return false;
            }
        } else {
            s_ocp_cnt = 0;
        }
    } else {
        s_ocp_cnt = 0;
    }

    // 3. 更新电角度
    ctrl_mode_t mode = s_mode;
    float theta = s_theta;
    if (mode == MODE_SPIN) {
        theta += s_we_cmd * PWM_TS;
        if (theta >= TWO_PI_F) theta -= TWO_PI_F;
        else if (theta < 0.0f) theta += TWO_PI_F;
        s_theta = theta;
    }

    float st, ct;
    fast_sincosf(theta, &st, &ct);

    // 4. 等幅值 Clarke + Park
    float i_alpha = ia;
    float i_beta  = (ia + 2.0f * ib) * INV_SQRT3_F;
    float id =  i_alpha * ct + i_beta * st;
    float iq = -i_alpha * st + i_beta * ct;

    float vd = s_vd_cmd;
    float vq = s_vq_cmd;

    // 5. Ls 阶跃采样记录
    if (mode == MODE_LS_CAPTURE) {
        int idx = s_ls_idx;
        if (idx < LS_SAMPLES) {
            s_ls_acc[idx] += id;
            s_ls_idx = idx + 1;
        }
        if (s_ls_idx >= LS_SAMPLES) {
            s_vd_cmd = 0.0f;
            s_mode = MODE_HOLD_VD;
            s_ls_done = true;
        }
    }

    // 6. 稳态均值累加
    if (s_avg_en) {
        s_sum_ia += ia;
        s_sum_ib += ib;
        s_sum_id += id;
        s_sum_iq += iq;
        s_sum_vd += vd;
        s_sum_vq += vq;
        uint32_t cnt = s_avg_cnt + 1;
        s_avg_cnt = cnt;
        if (cnt >= AVG_TICKS) {
            s_avg_en = false;
            s_avg_done = true;
        }
    }

    // 7. 反 Park + SVPWM (中点注入) 写入影子寄存器
    if (!s_pwm_on || mode == MODE_IDLE) {
        vd = 0.0f;
        vq = 0.0f;
    }
    float v_alpha = vd * ct - vq * st;
    float v_beta  = vd * st + vq * ct;

    float va = v_alpha;
    float vb = -0.5f * v_alpha + (SQRT3_F * 0.5f) * v_beta;
    float vc = -0.5f * v_alpha - (SQRT3_F * 0.5f) * v_beta;

    float vmin = va;
    if (vb < vmin) vmin = vb;
    if (vc < vmin) vmin = vc;
    float vmax = va;
    if (vb > vmax) vmax = vb;
    if (vc > vmax) vmax = vc;
    float vmid = -0.5f * (vmin + vmax);

    float inv_vbus = 1.0f / s_vbus_v;
    float da = clampf(0.5f + (va + vmid) * inv_vbus, DUTY_MIN, DUTY_MAX);
    float db = clampf(0.5f + (vb + vmid) * inv_vbus, DUTY_MIN, DUTY_MAX);
    float dc = clampf(0.5f + (vc + vmid) * inv_vbus, DUTY_MIN, DUTY_MAX);

    // 中心对齐：高电平对称分布于 TEP 两侧 -> cmp = peak * (1 - duty)
    uint32_t ca = (uint32_t)((float)PWM_PEAK_TICKS * (1.0f - da) + 0.5f);
    uint32_t cb = (uint32_t)((float)PWM_PEAK_TICKS * (1.0f - db) + 0.5f);
    uint32_t cc = (uint32_t)((float)PWM_PEAK_TICKS * (1.0f - dc) + 0.5f);

    mcpwm_comparator_set_compare_value(s_cmpr[0], ca);
    mcpwm_comparator_set_compare_value(s_cmpr[1], cb);
    mcpwm_comparator_set_compare_value(s_cmpr[2], cc);
    return false;
}

// ==================== 外设初始化 ====================
static void gpio_init_board(void)
{
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << PIN_M_EN) |
                        (1ULL << PIN_M1_IN1) | (1ULL << PIN_M1_IN2) | (1ULL << PIN_M1_IN3),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_cfg));
    gpio_set_level(PIN_M_EN, 0);
    gpio_set_level(PIN_M1_IN1, 0);    // 防止 U10 上电后悬空
    gpio_set_level(PIN_M1_IN2, 0);
    gpio_set_level(PIN_M1_IN3, 0);
}

static void adc_init_board(void)
{
    // ADC1: 两相 INA240
    adc_oneshot_unit_init_cfg_t cfg1 = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&cfg1, &s_adc1_h));

    adc_oneshot_chan_cfg_t ch_cfg = {
        .atten = ADC_ATTEN_CFG,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc1_h, ADC1_CH_CS1, &ch_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc1_h, ADC1_CH_CS2, &ch_cfg));

    adc_cali_line_fitting_config_t cali1_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_CFG,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_line_fitting(&cali1_cfg, &s_cali1_h) == ESP_OK) {
        int mv1 = 0, mv2 = 0;
        if (adc_cali_raw_to_voltage(s_cali1_h, 500, &mv1) == ESP_OK &&
            adc_cali_raw_to_voltage(s_cali1_h, 3000, &mv2) == ESP_OK && mv2 > mv1) {
            s_adc_k = (float)(mv2 - mv1) / 2500.0f;
            s_adc_b = (float)mv1 - s_adc_k * 500.0f;
            ESP_LOGI(TAG, "ADC1 线性校准: k=%.4f mV/LSB, b=%.1f mV", s_adc_k, s_adc_b);
        }
    } else {
        ESP_LOGW(TAG, "ADC1 eFuse 校准不可用，使用近似斜率 k=%.2f mV/LSB", s_adc_k);
    }

    // 先通过官方驱动完成一次预读 (配置 sar1_data_inv 等内部状态)
    int dummy = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc1_h, ADC1_CH_CS1, &dummy));
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc1_h, ADC1_CH_CS2, &dummy));

    // ADC2: 母线电压 VIN_MEA (仅在 PWM 关闭时读取，无并发冲突)
    adc_oneshot_unit_init_cfg_t cfg2 = {
        .unit_id = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&cfg2, &s_adc2_h));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc2_h, ADC2_CH_VBUS, &ch_cfg));

    adc_cali_line_fitting_config_t cali2_cfg = {
        .unit_id = ADC_UNIT_2,
        .atten = ADC_ATTEN_CFG,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_line_fitting(&cali2_cfg, &s_cali2_h) != ESP_OK) {
        ESP_LOGW(TAG, "ADC2 eFuse 校准不可用，Vbus 将按近似换算");
    }
}

static float read_vbus_once(void)
{
    int64_t sum_mv = 0;
    const int n = 32;
    for (int i = 0; i < n; i++) {
        int raw = 0, mv = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(s_adc2_h, ADC2_CH_VBUS, &raw));
        if (s_cali2_h && adc_cali_raw_to_voltage(s_cali2_h, raw, &mv) == ESP_OK) {
            sum_mv += mv;
        } else {
            sum_mv += (int)(s_adc_k * (float)raw + s_adc_b);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return ((float)sum_mv / (float)n) * VBUS_DIV_RATIO / 1000.0f;
}

static void calibrate_current_zero(void)
{
    // 切换 SAR1 为直读寄存器模式 (后续不再调用 adc_oneshot_read on ADC1)
    SENS.sar_read_ctrl.sar1_dig_force = 0;
    SENS.sar_meas_start1.meas1_start_force = 1;
    SENS.sar_meas_start1.sar1_en_pad_force = 1;

    const int n = 512;
    int64_t sa = 0, sb = 0;
    for (int i = 0; i < n; i++) {
        sa += adc1_read_raw_fast(ADC1_CH_CS1);
        sb += adc1_read_raw_fast(ADC1_CH_CS2);
        esp_rom_delay_us(20);
    }
    s_zero_raw_a = (float)sa / (float)n;
    s_zero_raw_b = (float)sb / (float)n;

    float vza = s_adc_k * s_zero_raw_a + s_adc_b;
    float vzb = s_adc_k * s_zero_raw_b + s_adc_b;
    ESP_LOGI(TAG, "零漂校准: CS1 raw=%.1f (%.0f mV), CS2 raw=%.1f (%.0f mV)",
             s_zero_raw_a, vza, s_zero_raw_b, vzb);
}

static void mcpwm_init_core1(void)
{
    mcpwm_timer_config_t timer_cfg = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_TIMER_RES_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN,
        .period_ticks = PWM_PERIOD_TICKS,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_cfg, &s_timer));

    mcpwm_oper_handle_t opers[3] = {NULL};
    const int pins[3] = {PIN_M0_IN1, PIN_M0_IN2, PIN_M0_IN3};

    for (int i = 0; i < 3; i++) {
        mcpwm_operator_config_t op_cfg = { .group_id = 0 };
        ESP_ERROR_CHECK(mcpwm_new_operator(&op_cfg, &opers[i]));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(opers[i], s_timer));

        mcpwm_comparator_config_t cmp_cfg = {
            .flags.update_cmp_on_tez = true,    // 影子寄存器在 TEZ 统一装载
        };
        ESP_ERROR_CHECK(mcpwm_new_comparator(opers[i], &cmp_cfg, &s_cmpr[i]));
        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(s_cmpr[i], PWM_PEAK_TICKS / 2));

        mcpwm_generator_config_t gen_cfg = { .gen_gpio_num = pins[i] };
        ESP_ERROR_CHECK(mcpwm_new_generator(opers[i], &gen_cfg, &s_gen[i]));
        ESP_ERROR_CHECK(mcpwm_generator_set_actions_on_compare_event(
            s_gen[i],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmpr[i], MCPWM_GEN_ACTION_HIGH),
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, s_cmpr[i], MCPWM_GEN_ACTION_LOW),
            MCPWM_GEN_COMPARE_EVENT_ACTION_END()));
        // 初始强制输出 LOW (FD6287: HIN=0, LIN#=0 -> 下管导通，预充自举电容)
        ESP_ERROR_CHECK(mcpwm_generator_set_force_level(s_gen[i], 0, true));
    }

    mcpwm_timer_event_callbacks_t cbs = {
        .on_empty = on_timer_empty,
    };
    // 在 Core 1 任务中调用注册，确保 TEZ 中断固定绑在 Core 1
    ESP_ERROR_CHECK(mcpwm_timer_register_event_callbacks(s_timer, &cbs, NULL));
    ESP_ERROR_CHECK(mcpwm_timer_enable(s_timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP));
}

static void pwm_enable_outputs(bool en)
{
    if (en) {
        s_pwm_on = true;
        for (int i = 0; i < 3; i++) {
            ESP_ERROR_CHECK(mcpwm_generator_set_force_level(s_gen[i], -1, true));
        }
    } else {
        s_pwm_on = false;
        for (int i = 0; i < 3; i++) {
            ESP_ERROR_CHECK(mcpwm_generator_set_force_level(s_gen[i], 0, true));
        }
    }
}

static void shutdown_safe(const char *reason)
{
    s_mode = MODE_IDLE;
    pwm_enable_outputs(false);
    gpio_set_level(PIN_M_EN, 0);
    ESP_LOGE(TAG, "已封波停机: %s", reason);
}

static bool sample_avg(float *ia, float *ib, float *id, float *iq, float *vd, float *vq)
{
    s_avg_cnt = 0;
    s_sum_ia = s_sum_ib = 0.0f;
    s_sum_id = s_sum_iq = 0.0f;
    s_sum_vd = s_sum_vq = 0.0f;
    s_avg_done = false;
    s_avg_en = true;

    while (!s_avg_done) {
        if (s_fault) return false;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    float inv = 1.0f / (float)AVG_TICKS;
    if (ia) *ia = s_sum_ia * inv;
    if (ib) *ib = s_sum_ib * inv;
    if (id) *id = s_sum_id * inv;
    if (iq) *iq = s_sum_iq * inv;
    if (vd) *vd = s_sum_vd * inv;
    if (vq) *vq = s_sum_vq * inv;
    return true;
}

static bool measure_flux_at_fe(float fe_hz, float v_spin, float rs, float ls, float vdt,
                               float *psi_raw_out, float *psi_comp_out)
{
    float we_target = TWO_PI_F * fe_hz;
    float we_now = s_we_cmd;
    s_vd_cmd = v_spin;
    s_vq_cmd = 0.0f;
    s_mode = MODE_SPIN;

    const int steps = 100;
    for (int i = 1; i <= steps; i++) {
        if (s_fault) return false;
        s_we_cmd = we_now + (we_target - we_now) * ((float)i / (float)steps);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    // 稳态等待阻尼衰减
    vTaskDelay(pdMS_TO_TICKS(1000));

    float id = 0, iq = 0, vd = 0, vq = 0;
    if (!sample_avg(NULL, NULL, &id, &iq, &vd, &vq)) return false;

    float ed = vd - rs * id + we_target * ls * iq;
    float eq = vq - rs * iq - we_target * ls * id;
    float psi_raw = sqrtf(ed * ed + eq * eq) / we_target;

    float imag = sqrtf(id * id + iq * iq);
    float vd_c = vd, vq_c = vq;
    if (vdt > 0.0f && imag > 0.05f) {
        vd_c -= vdt * (id / imag);
        vq_c -= vdt * (iq / imag);
    }
    float ed_c = vd_c - rs * id + we_target * ls * iq;
    float eq_c = vq_c - rs * iq - we_target * ls * id;
    float psi_comp = sqrtf(ed_c * ed_c + eq_c * eq_c) / we_target;

    ESP_LOGI(TAG, "fe=%.0f Hz (we=%.1f): Vd=%.2f V, Id=%.3f A, Iq=%.3f A -> psi_raw=%.5f Wb, psi_comp=%.5f Wb",
             fe_hz, we_target, vd, id, iq, psi_raw, psi_comp);
    *psi_raw_out = psi_raw;
    *psi_comp_out = psi_comp;
    return true;
}

// ==================== 测量主流程 (Core 1) ====================
static void meas_task(void *arg)
{
    init_sin_lut();
    gpio_init_board();
    adc_init_board();

    // 1. 先在 PWM 关闭状态下测量母线电压 Vbus
    s_vbus_v = read_vbus_once();
    ESP_LOGI(TAG, "实测母线电压 Vbus = %.2f V", s_vbus_v);
    if (s_vbus_v < VBUS_MIN_V || s_vbus_v > VBUS_MAX_V) {
        shutdown_safe("Vbus 超出 9–15 V 安全范围，请检查电源或 VIN_MEA 分压");
        vTaskDelete(NULL);
        return;
    }

    // 2. 使能 10 V 驱动电源，等待电容建立后做电流零漂校准
    gpio_set_level(PIN_M_EN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    calibrate_current_zero();

    // 3. 启动 Core 1 MCPWM 与 TEZ 中断 (此时输出仍强制 LOW)
    mcpwm_init_core1();
    vTaskDelay(pdMS_TO_TICKS(10));

    // 开启输出 (Vd=0, Vq=0)
    s_theta = 0.0f;
    s_vd_cmd = 0.0f;
    s_vq_cmd = 0.0f;
    s_mode = MODE_HOLD_VD;
    pwm_enable_outputs(true);
    vTaskDelay(pdMS_TO_TICKS(50));

    // ==================== 步骤 1: 两点法测 Rs & Vdt ====================
    ESP_LOGI(TAG, "---- [1/4] 两点法测 Rs / Vdt ----");
    s_vd_cmd = V_RS_STEP1;
    vTaskDelay(pdMS_TO_TICKS(300));

    float ia1 = 0, ib1 = 0, id1 = 0, iq1 = 0;
    if (!sample_avg(&ia1, &ib1, &id1, &iq1, NULL, NULL)) {
        shutdown_safe("Rs 测试第 1 点触发过流 (请检查是否为低阻航模 2208)");
        vTaskDelete(NULL);
        return;
    }
    if (id1 < -0.02f) {
        s_i_sign = -1.0f;
        ia1 = -ia1; ib1 = -ib1; id1 = -id1; iq1 = -iq1;
        ESP_LOGW(TAG, "检测到电流极性反向，已自动将 s_i_sign 设为 -1.0f (正式代码请同步修改)");
    }
    ESP_LOGI(TAG, "Vd1=%.2f V: Ia=%.3f A, Ib=%.3f A, Id1=%.3f A, Iq1=%.3f A",
             V_RS_STEP1, ia1, ib1, id1, iq1);
    if (fabsf(ia1) > 0.05f && ib1 * ia1 > 0.0f) {
        ESP_LOGW(TAG, "警告: Ib 与 Ia 同号，请核对 CS1/CS2 是否与 M0_IN1/IN2 相序对应");
    }

    s_vd_cmd = V_RS_STEP2;
    vTaskDelay(pdMS_TO_TICKS(300));
    float ia2 = 0, ib2 = 0, id2 = 0, iq2 = 0;
    if (!sample_avg(&ia2, &ib2, &id2, &iq2, NULL, NULL)) {
        shutdown_safe("Rs 测试第 2 点触发过流");
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "Vd2=%.2f V: Ia=%.3f A, Ib=%.3f A, Id2=%.3f A, Iq2=%.3f A",
             V_RS_STEP2, ia2, ib2, id2, iq2);

    float di = id2 - id1;
    if (di < 0.03f) {
        shutdown_safe("电流增量过小 (<0.03 A)，请检查电机接线或采样电阻");
        vTaskDelete(NULL);
        return;
    }
    float rs = (V_RS_STEP2 - V_RS_STEP1) / di;
    float vdt = V_RS_STEP1 - rs * id1;
    ESP_LOGI(TAG, "结果: Rs = %.3f Ohm, 等效死区压降 Vdt = %.3f V", rs, vdt);

    // ==================== 步骤 2: 8 次平均阶跃测 Ls ====================
    ESP_LOGI(TAG, "---- [2/4] 阶跃响应测 Ls (8 次平均) ----");
    for (int k = 0; k < LS_SAMPLES; k++) s_ls_acc[k] = 0.0f;

    for (int trial = 0; trial < LS_TRIALS; trial++) {
        s_vd_cmd = 0.0f;
        s_mode = MODE_HOLD_VD;
        vTaskDelay(pdMS_TO_TICKS(60));
        if (s_fault) {
            shutdown_safe("Ls 测试前触发过流");
            vTaskDelete(NULL);
            return;
        }
        s_ls_idx = 0;
        s_ls_done = false;
        s_vd_cmd = V_LS_STEP;
        s_mode = MODE_LS_CAPTURE;
        while (!s_ls_done) {
            if (s_fault) {
                shutdown_safe("Ls 阶跃触发过流");
                vTaskDelete(NULL);
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    for (int k = 0; k < LS_SAMPLES; k++) {
        s_ls_acc[k] /= (float)LS_TRIALS;
    }

    float i0 = s_ls_acc[0];
    float i_ss = 0.0f;
    for (int k = 96; k < LS_SAMPLES; k++) i_ss += s_ls_acc[k];
    i_ss /= 32.0f;

    printf("前 20 拍阶跃电流 Id(A): ");
    for (int k = 0; k < 20; k++) {
        printf("%.3f%s", s_ls_acc[k], (k == 19) ? "\n" : ", ");
    }

    float ls = 0.0f;
    float span = i_ss - i0;
    if (span > 0.05f) {
        int n = 0;
        double st = 0.0, sy = 0.0, stt = 0.0, sty = 0.0;
        bool entered = false;
        for (int k = 0; k < 90; k++) {
            float frac = (s_ls_acc[k] - i0) / span;
            if (frac >= 0.15f && frac <= 0.88f) {
                entered = true;
                double tk = (double)k * (double)PWM_TS;
                double yk = log((double)(1.0f - frac));
                st += tk; sy += yk; stt += tk * tk; sty += tk * yk;
                n++;
            } else if (entered && frac > 0.88f) {
                break;
            }
        }
        double denom = (double)n * stt - st * st;
        if (n >= 2 && denom > 1e-18) {
            double slope = ((double)n * sty - st * sy) / denom;
            if (slope < -1.0) {
                ls = (float)((double)rs / (-slope));
            }
        }
        if (ls > 0.0f) {
            ESP_LOGI(TAG, "结果: Ls = %.3f mH (拟合点数=%d, I_ss=%.3f A)", ls * 1000.0f, n, i_ss);
        } else {
            ls = 0.0025f;
            ESP_LOGW(TAG, "有效上升沿点数不足 (n=%d, I_ss=%.3f A)，暂按 %.2f mH 继续测磁链",
                     n, i_ss, ls * 1000.0f);
        }
    } else {
        ls = 0.0025f;
        ESP_LOGW(TAG, "阶跃幅值偏小，暂按 %.2f mH 继续", ls * 1000.0f);
    }

    // ==================== 步骤 3: 30 Hz / 50 Hz 测磁链 psi_f ====================
    ESP_LOGI(TAG, "---- [3/4] 旋转模长法测永磁磁链 psi_f ----");
    float psi30_raw = 0, psi30_c = 0, psi50_raw = 0, psi50_c = 0;
    s_we_cmd = 0.0f;
    if (!measure_flux_at_fe(30.0f, V_PSI_30HZ, rs, ls, vdt, &psi30_raw, &psi30_c) ||
        !measure_flux_at_fe(50.0f, V_PSI_50HZ, rs, ls, vdt, &psi50_raw, &psi50_c)) {
        shutdown_safe("磁链测试期间触发过流");
        vTaskDelete(NULL);
        return;
    }

    float psi_avg = 0.5f * (psi30_c + psi50_c);
    float diff_pct = (psi_avg > 1e-6f) ? fabsf(psi30_c - psi50_c) / psi_avg * 100.0f : 999.0f;
    ESP_LOGI(TAG, "结果: 建议 psi_f = %.5f Wb (两转速差异 %.1f%%)", psi_avg, diff_pct);

    // ==================== 步骤 4: 极对数辅助核对 ====================
    ESP_LOGI(TAG, "---- [4/4] 极对数辅助核对 (请在外壳做标记) ----");
    s_mode = MODE_HOLD_VD;
    s_we_cmd = 0.0f;
    s_theta = 0.0f;
    s_vd_cmd = V_PP_ALIGN;
    s_vq_cmd = 0.0f;
    vTaskDelay(pdMS_TO_TICKS(2500));
    ESP_LOGI(TAG, "开始缓慢步进 7 个电周期，请观察转子回到标记点时打印的序号...");

    for (int rev = 1; rev <= 7; rev++) {
        const int sub = 64;
        for (int s = 1; s <= sub; s++) {
            if (s_fault) {
                shutdown_safe("极对数步进期间触发过流");
                vTaskDelete(NULL);
                return;
            }
            s_theta = TWO_PI_F * ((float)s / (float)sub);
            if (s_theta >= TWO_PI_F) s_theta = 0.0f;
            vTaskDelay(pdMS_TO_TICKS(15));
        }
        ESP_LOGI(TAG, "完成第 %d 个电周期", rev);
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    // 测完安全停机并打印复制用头文件片段
    s_mode = MODE_IDLE;
    pwm_enable_outputs(false);
    gpio_set_level(PIN_M_EN, 0);

    printf("\n===== 可直接复制到无感 FOC 工程的实测参数 =====\n");
    printf("#define I_SENSE_SIGN     %.1ff\n", s_i_sign);
    printf("#define MOTOR_RS_OHM     %.3ff\n", rs);
    printf("#define MOTOR_LS_H       %.6ff   // %.3f mH\n", ls, ls * 1000.0f);
    printf("#define MOTOR_FLUX_WB    %.6ff   // %.3f mWb\n", psi_avg, psi_avg * 1000.0f);
    printf("#define INV_VDT_VOLT     %.3ff   // 死区等效压降初值\n", (vdt > 0.0f) ? vdt : 0.0f);
    printf("===============================================\n");

    vTaskDelete(NULL);
}

void app_main(void)
{
    // 所有 FOC / MCPWM 初始化固定在 Core 1，避免与后续串口或其他系统任务抢占
    xTaskCreatePinnedToCore(meas_task, "foc_meas", 8192, NULL, 10, NULL, 1);
}
```