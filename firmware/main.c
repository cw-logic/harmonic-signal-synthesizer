#include "basic_function.h"
#include "sac_dac.h"
#include "wave_table.h"
#include "dds_engine.h"
#include "screen_driver.h"
#include "external_control.h"

/******************* 常量定义 **********************/
#define DC_BIAS             2048        // 12位DAC直流偏置
#define HARMONIC_NUM        9
#define RX_BUFFER_SIZE      6      
#define WAVE_TABLE_SIZE     4096    
#define AMP_SHIFT           12          // 幅度系数小数位
#define TX_BUFFER_SIZE      30
#define FRAME_END_FLAG      0xFF        // 帧结束标志
#define TARGET_POINTS       200         // 固定发送200个点
#define ENCODER_CW          1           // 顺时针
#define ENCODER_CCW         0           // 逆时针
#define UART_SEND_BUF_SIZE  15      
/***************************************************/
static const char *PREFIX_AMP = "ap";
static const char *PREFIX_PHASE = "ph";
static const char *PREFIX_j = "j";
static const char *PREFIX_FOUT = "fq.val=";
static char uart_tx_buf[UART_SEND_BUF_SIZE];


// 输出频率
static uint16_t f_out = 1000;
static uint16_t lase_fout = 0;

// DDS 谐波参数结构体
typedef struct {
    uint32_t phase_accumulator;
    uint32_t ftw;           // 频率控制字
    uint32_t pcw;           // 相位控制字
    uint16_t amp;           // 幅度值 0~100
    uint16_t amp_factor_k;  // 幅度系数 Q12格式
} HarmonicPara;

static HarmonicPara harPara[HARMONIC_NUM] = {0};

// 字符型参数
typedef struct {
    uint8_t amp[RX_BUFFER_SIZE];
    uint8_t phase[RX_BUFFER_SIZE];
} HarmonicChar;

static HarmonicChar harChar[HARMONIC_NUM] = {0};
static uint8_t charFout[RX_BUFFER_SIZE] = {0};

typedef struct {
    uint16_t amp;
    uint16_t phase;
} HarmonicUint;

static HarmonicUint haruint[HARMONIC_NUM] = {0};

#pragma DATA_SECTION(harmonic_synth_wave_table_ping, "my_data")
static int16_t harmonic_synth_wave_table_ping[WAVE_TABLE_SIZE];
#pragma DATA_SECTION(harmonic_synth_wave_table_pong, "my_data")
static int16_t harmonic_synth_wave_table_pong[WAVE_TABLE_SIZE];
static int16_t *active_wave_table = harmonic_synth_wave_table_ping; // 当前活动的波形表指针
static int16_t *backup_wave_table = harmonic_synth_wave_table_pong; // 波形表更新请求标志
// 波形表更新请求标志
static uint8_t waveTable_update_request = 0;
static uint8_t waveTable_swap_request = 0;
// 新增标志位
static uint8_t waveTable_ready = 0;
static uint8_t waveTable_updating = 0;  // 标记是否正在更新

static uint32_t wave_phase_accumulator = 0;  // 全局波形表相位累加器
static uint32_t wave_ftw = 0;                // 波形表频率控制字

static uint8_t freqUpdate_flag = 0;
static uint8_t ampUpdate_flag = 0;
static uint8_t phaseUpdate_flag = 0;
static uint8_t random_generator_flag = 1;
static uint8_t amp_scale_falg = 0;

// 屏幕数据接收
static uint8_t receiveByte = 0;
typedef enum {
    WAIT_HEADER_1,
    WAIT_HEADER_2,
    WAIT_HEADER_3,
    WAIT_HEADER_4,
    RECV_FREQ_DATA
} RxState;
RxState rxState = WAIT_HEADER_1;
static u8 dataReceivedFlag = 0;
typedef enum {
    HARMONIC_ONE_FLAG,
    HARMONIC_TWO_FLAG,
    HARMONIC_THREE_FLAG,
    HARMONIC_FOUR_FLAG,
    HARMONIC_FIVE_FLAG,
    HARMONIC_SIX_FLAG,
    HARMONIC_SEVEN_FLAG,
    HARMONIC_EIGHT_FLAG,
    HARMONIC_NINE_FLAG
} DataFlag;
DataFlag rxFlag;
// 波形数据发送回屏幕

static char tx_buffer[TX_BUFFER_SIZE] = {0};

// =============================
static uint8_t freq_rxIndex = 0;
static uint8_t amp_rxIndex[HARMONIC_NUM] = {0};
static uint8_t phase_rxIndex[HARMONIC_NUM] = {0};
static uint8_t isbaseWave = 0;

// 3秒定时
static uint32_t tick_cnt = 0;
static uint16_t ms_cnt = 0;
static uint8_t update_wave_3s_flag = 0;

// 波形类型
typedef enum {
    WAVE_SIN = 0,
    WAVE_SQUARE = 1,
    WAVE_TRIANGLE = 2
} WaveTypeDef;

// 外部控制
typedef enum {
    HARMONIC_ONE,
    HARMONIC_TWO,
    HARMONIC_THREE,
    HARMONIC_FOUR,
    HARMONIC_FIVE,
    HARMONIC_SIX,
    HARMONIC_SEVEN,
    HARMONIC_EIGHT,
    HARMONIC_NINE
} Harmonic;
Harmonic harmonic_order = HARMONIC_ONE;
typedef enum{
    REGAMPLITUDE,
    REGFREQ,
    REGPHASE
}RegulateType;
RegulateType regulate_para = REGFREQ;

// 函数声明
static void DDS_Harmonic_Init(void);
static void DDS_UpdateAllHarmonic(void);
void Set_Sine_Wave(uint16_t freq, uint8_t amp);
void Set_Square_Wave(uint16_t freq, uint8_t amp);
void Set_Triangle_Wave(uint16_t freq, uint8_t amp);
void Random_Update_Wave(void);
static void Update_WaveTable(void);
static void Update_WaveTable_To_Buffer(int16_t *buffer);
void Send_WaveTable_To_Screen(int16_t *buffer);
void Send_FreqData_To_Screen(void);
uint32_t Phase_Comp(uint16_t freq);

// ===================== 主函数 =====================
void main(void)
{
    WDTCTL = WDTHOLD | WDTPW;

    Clock_SwitchToXT1_24p576MHz();
    GPIO_Init();
    DAC_Init();
    TimerB_Init();
    Driver_Init();
    External_Control_Init();
    //继电器控制引脚
    P3DIR|=BIT5;
    P3OUT&=~BIT5;
    PM5CTL0 &= ~LOCKLPM5;

    DDS_Harmonic_Init();
    srand(12345);
    Set_Sine_Wave(1000, 100);
    
    // 初始生成波形表
    Update_WaveTable();
    waveTable_ready = 1;

    __bis_SR_register(GIE);

    while (1) {
        // ============= 频率更新 =============
        if (freqUpdate_flag) {
            freqUpdate_flag = 0;
            DDS_UpdateAllHarmonic();
            Send_FreqData_To_Screen();
        }

        // ============= 幅度更新 =============
        if (ampUpdate_flag) {
            uint16_t i;
            if(harPara[0].amp <= 20)  amp_scale_falg = 1;
            for (i = 0; i < HARMONIC_NUM; i++) {
                if(amp_scale_falg){
                    harPara[i].amp_factor_k = AMP_LUT[harPara[i].amp*10];
                }else{
                    harPara[i].amp_factor_k = AMP_LUT[harPara[i].amp];
                }
            }
            if(amp_scale_falg){
                P3OUT|=BIT5;
            }else{
                P3OUT&=~BIT5;
            }  
            amp_scale_falg = 0;
            waveTable_update_request = 1;
            ampUpdate_flag = 0;
        }
        
        // ============= 相位更新 =============
        if (phaseUpdate_flag) {
            phaseUpdate_flag = 0;
            waveTable_update_request = 1;
        }
        
        // ============= 波形表更新 =============
        if (waveTable_update_request && !waveTable_updating) {
            waveTable_updating = 1;
            Update_WaveTable_To_Buffer(backup_wave_table);
            waveTable_swap_request = 1;
            waveTable_update_request = 0;
            waveTable_updating = 0;
            Send_WaveTable_To_Screen(backup_wave_table);
        }

        // ========== 3秒随机波形 ==========
        if (update_wave_3s_flag) {
            update_wave_3s_flag = 0;
            Random_Update_Wave();
        }

        // ============ 屏幕数据处理 ===========
        if (dataReceivedFlag) {
            random_generator_flag = 0;
            dataReceivedFlag = 0;

            if (isbaseWave) {
                isbaseWave = 0;
                lase_fout = f_out;
                f_out = str_to_int(charFout, freq_rxIndex);
                if (f_out != lase_fout)
                    freqUpdate_flag = 1;
            }

            uint8_t n = rxFlag;
            haruint[n].amp = str_to_int(harChar[n].amp, amp_rxIndex[n]);
            harPara[n].amp = haruint[n].amp;

            if (harPara[n].amp != 0) {
                haruint[n].phase = str_to_int(harChar[n].phase, phase_rxIndex[n]);
                harPara[n].pcw = DDS_SetPhase(haruint[n].phase);
                ampUpdate_flag = 1;
            } else {
                harPara[n].amp_factor_k = 0;
                ampUpdate_flag = 1;
            }

            amp_rxIndex[n] = 0;
            phase_rxIndex[n] = 0;
            freq_rxIndex = 0;
            rxState = WAIT_HEADER_1;
        }
    }

}

// ===================== DAC中断 =====================
#pragma vector = SAC0_SAC2_VECTOR
__interrupt void SAC0_ISR(void)
{
    if (SAC0IV == SACIV_4) {
        // 检查是否需要切换波形表
        if (waveTable_swap_request && !waveTable_updating) {
            int16_t *temp = active_wave_table;
            active_wave_table = backup_wave_table;
            backup_wave_table = temp;
            waveTable_swap_request = 0;
        }
        
        // DAC始终输出，不管是否在更新
        if (waveTable_ready) {  // 只要初始化完成就输出
            wave_phase_accumulator += wave_ftw;
            uint16_t index = (uint16_t)(wave_phase_accumulator >> (32 - 12));
            int32_t output_sample = active_wave_table[index];
            uint16_t dac_value = (uint16_t)(output_sample + DC_BIAS);
            if (dac_value > 4095) dac_value = 4095;
            
            SAC0DAT = dac_value;
        }
        
        // 定时器随机波形
        if (random_generator_flag) {
            ms_cnt++;
            if (ms_cnt >= 90) {
                ms_cnt = 0;
                tick_cnt++;
                if (tick_cnt >= 3000) {
                    tick_cnt = 0;
                    update_wave_3s_flag = 1;
                }
            }
        }
    }
}

// ===================== UART中断 =====================
#pragma vector=USCI_A0_VECTOR
__interrupt void USCI_A0_ISR(void)
{
    switch (__even_in_range(UCA0IV, USCI_UART_UCTXCPTIFG)) {
    case USCI_NONE: break;
    case USCI_UART_UCRXIFG:
        receiveByte = UCA0RXBUF;
        switch (rxState) {
        case WAIT_HEADER_1:
            switch (receiveByte) {
            case 0X01: rxFlag = HARMONIC_ONE_FLAG; rxState = RECV_FREQ_DATA; isbaseWave = 1; break;
            case 0X02: rxFlag = HARMONIC_TWO_FLAG; rxState = WAIT_HEADER_4; break;
            case 0X03: rxFlag = HARMONIC_THREE_FLAG; rxState = WAIT_HEADER_4; break;
            case 0X04: rxFlag = HARMONIC_FOUR_FLAG; rxState = WAIT_HEADER_4; break;
            case 0X05: rxFlag = HARMONIC_FIVE_FLAG; rxState = WAIT_HEADER_4; break;
            case 0X06: rxFlag = HARMONIC_SIX_FLAG; rxState = WAIT_HEADER_4; break;
            case 0X07: rxFlag = HARMONIC_SEVEN_FLAG; rxState = WAIT_HEADER_4; break;
            case 0X08: rxFlag = HARMONIC_EIGHT_FLAG; rxState = WAIT_HEADER_4; break;
            case 0X09: rxFlag = HARMONIC_NINE_FLAG; rxState = WAIT_HEADER_4; break;
            }
            break;
        case WAIT_HEADER_2:
            if (receiveByte == 0XEB) {
                rxState = WAIT_HEADER_3;
            } else {
                harChar[rxFlag].amp[amp_rxIndex[rxFlag]++] = receiveByte;
            }
            break;
        case RECV_FREQ_DATA:
            if (receiveByte == 0XEA) {
                rxState = WAIT_HEADER_2;
            } else {
                if (freq_rxIndex < RX_BUFFER_SIZE) {
                    charFout[freq_rxIndex++] = receiveByte;
                }
            }
            break;
        case WAIT_HEADER_3:
            if (receiveByte == 0XFF) {
                dataReceivedFlag = 1;
            } else {
                harChar[rxFlag].phase[phase_rxIndex[rxFlag]++] = receiveByte;
            }
            break;
        case WAIT_HEADER_4:
            if (receiveByte == 0XEA) rxState = WAIT_HEADER_2;
            break;
        default: break;
        }
        __no_operation();
        break;
    case USCI_UART_UCTXIFG: break;
    case USCI_UART_UCSTTIFG: break;
    case USCI_UART_UCTXCPTIFG: break;
    default: break;
    }
}
// ===================== 外部控制中断 =====================
#pragma vector=PORT2_VECTOR
__interrupt void PORT2_ISR(void)
{
    uint8_t encoder_b_current;
    uint8_t encoder_direction;
    uint8_t index;
    
    switch(P2IV)
    {
        case P2IV__P2IFG0:  // P2.0 旋转编码器A相
            encoder_b_current = (P6IN & BIT4) ? 1 : 0;
            encoder_direction = (encoder_b_current == 0) ? ENCODER_CW : ENCODER_CCW;
            
            index = harmonic_order;  // 0-8对应HARMONIC_ONE到NINE
            
            switch(regulate_para)
            {
                case REGAMPLITUDE:
                    if(encoder_direction == ENCODER_CW)
                    {
                        if(harPara[index].amp < 250) {
                            harPara[index].amp++;
                            haruint[index].amp = harPara[index].amp;  // 同步更新haruint
                        }
                    }
                    else
                    {
                        if(harPara[index].amp > 0) {
                            harPara[index].amp--;
                            haruint[index].amp = harPara[index].amp;  // 同步更新haruint
                        }
                    }
                    ampUpdate_flag = 1;
                break;
                
                case REGFREQ:
                    if(index == 0)  // 只有基频可调频率
                    {
                        if(encoder_direction == ENCODER_CW)
                        {
                            if(f_out < 1000) f_out += 1;
                        }
                        else
                        {
                            if(f_out > 1) f_out -= 1;
                        }
                        freqUpdate_flag = 1;
                    }
                break;
                
                case REGPHASE:
                    if(encoder_direction == ENCODER_CW)
                    {
                        if(haruint[index].phase < 360) haruint[index].phase++;
                    }
                    else
                    {
                        if(haruint[index].phase > 0) haruint[index].phase--;
                    }
                    harPara[index].pcw = DDS_SetPhase(haruint[index].phase);
                    phaseUpdate_flag = 1;
                break;
                
                default: break;
            }
        break;
        
        case P2IV__P2IFG1: // 频率模式
            regulate_para = REGFREQ;
        break;
        
        case P2IV__P2IFG2:  // 切换谐波
            harmonic_order++;
            if(harmonic_order > HARMONIC_NINE) harmonic_order = HARMONIC_ONE;
        break;
        
        case P2IV__P2IFG4:  // 相位模式
            regulate_para = REGPHASE;

        break;
        
        case P2IV__P2IFG5:  // 幅度模式
            regulate_para = REGAMPLITUDE;
        break;
        
        default: break;
    }
}
// ======== 波形表更新函数===============
static void Update_WaveTable_To_Buffer(int16_t *buffer)
{
    uint16_t i;
    uint8_t k;
    
    // 预计算整个波形表到指定缓冲区
    for (i = 0; i < WAVE_TABLE_SIZE; i++) {
        int32_t sum = 0;
        
        for (k = 0; k < HARMONIC_NUM; k++) {
            if (harPara[k].amp_factor_k != 0) {
                uint16_t harmonic_index;
                
                // 每个谐波在波形表位置 i 处的相位索引
                if (k == 0) {
                    harmonic_index = i;
                } else {
                    harmonic_index = (i * (k + 1)) % WAVE_TABLE_SIZE;
                }
                
                // 加上相位偏移
                uint16_t phase_offset = (uint16_t)((harPara[k].pcw - Phase_Comp((k+1)*f_out)) >> 20);
                harmonic_index = (harmonic_index + phase_offset) % WAVE_TABLE_SIZE;
                
                // 从正弦表中取值并累加
                int16_t sample = SINE_LUT[harmonic_index];
                sum += ((int32_t)sample * harPara[k].amp_factor_k) >> AMP_SHIFT;
            }
        }
        
        // 限幅
        if (sum > 2047) sum = 2047;
        if (sum < -2047) sum = -2047;
        
        buffer[i] = (int16_t)sum;
    }
}
// ===================== 波形表更新函数 =====================
static void Update_WaveTable(void)
{
    Update_WaveTable_To_Buffer(backup_wave_table);
    waveTable_swap_request = 1;
}

// ===================== 初始化函数 =====================
static void DDS_Harmonic_Init(void)
{
    uint16_t i;
    wave_ftw = DDS_CalcFword(f_out);  
    harPara[0].ftw = DDS_CalcFword(f_out);
    harPara[0].pcw = PHASE_LUT[9];
    harPara[0].amp = 100;
    harPara[0].amp_factor_k = AMP_LUT[100];

    for (i = 1; i < HARMONIC_NUM; i++) {
        harPara[i].ftw = (i + 1) * harPara[0].ftw;
        harPara[i].pcw = 0 ;
        harPara[i].amp = 0;
        harPara[i].amp_factor_k = 0;
    }
    
    // 初始化双缓冲
    Update_WaveTable_To_Buffer(harmonic_synth_wave_table_ping);
    Update_WaveTable_To_Buffer(harmonic_synth_wave_table_pong);
    active_wave_table = harmonic_synth_wave_table_ping;
    backup_wave_table = harmonic_synth_wave_table_pong;
    waveTable_ready = 1;
}

// ===================== 更新所有谐波频率 =====================
static void DDS_UpdateAllHarmonic(void)
{
    uint32_t current_phase = wave_phase_accumulator;
    
    // 更新频率控制字
    uint32_t old_ftw = wave_ftw;
    wave_ftw = DDS_CalcFword(f_out);
    if(old_ftw != 0) {
        uint32_t phase_angle = (uint32_t)(((uint64_t)current_phase * 360) >> 32);
        wave_phase_accumulator = (uint32_t)(((uint64_t)phase_angle * wave_ftw) / 360);
    }
}

// ===================== 波形设置函数 =====================
void Set_Sine_Wave(uint16_t freq, uint8_t amp)
{
    uint16_t i;
    
    f_out = freq;
    harPara[0].amp = amp;
    for (i = 1; i < HARMONIC_NUM; i++) {
        harPara[i].amp = 0;
        harPara[i].amp_factor_k = 0;
    }
    for (i = 0; i < HARMONIC_NUM; i++) {
        harPara[i].pcw = 0;
        haruint[i].amp = harPara[i].amp;
        haruint[i].phase = Phase_to_Angle(harPara[i].pcw );
    }
    freqUpdate_flag = 1;
    ampUpdate_flag = 1;
}
void Set_Square_Wave(uint16_t freq, uint8_t amp)
{
    uint16_t i;
    
    f_out = freq;
    
    harPara[0].amp = amp;
    harPara[1].amp = 0;
    harPara[2].amp = amp / 3;
    harPara[3].amp = 0;
    harPara[4].amp = amp / 5;
    harPara[5].amp = 0;
    harPara[6].amp = amp / 7;
    harPara[7].amp = 0;
    harPara[8].amp = amp / 9;

    for (i = 0; i < HARMONIC_NUM; i++) {
        harPara[i].pcw = 0 ;
        haruint[i].amp = harPara[i].amp;
        haruint[i].phase = Phase_to_Angle(harPara[i].pcw);
    }
    
    freqUpdate_flag = 1;
    ampUpdate_flag = 1;
}
void Set_Triangle_Wave(uint16_t freq, uint8_t amp)
{
    
    f_out = freq;
    uint8_t i = 0;
    harPara[0].amp = amp;
    harPara[1].amp = 0;
    harPara[2].amp = amp / 9;
    harPara[3].amp = 0;
    harPara[4].amp = amp / 25;
    harPara[5].amp = 0;
    harPara[6].amp = amp / 49;
    harPara[7].amp = 0;
    harPara[8].amp = amp / 81;

    harPara[0].pcw = 0;
    harPara[2].pcw = 2147483648UL ;
    harPara[4].pcw = 0 ;
    harPara[6].pcw = 2147483648UL;
    harPara[8].pcw = 0;
    for (i = 0; i < HARMONIC_NUM; i++) {
        haruint[i].amp = harPara[i].amp;
        haruint[i].phase = Phase_to_Angle(harPara[i].pcw );
    }
    freqUpdate_flag = 1;
    ampUpdate_flag = 1;
}
// ===================== 随机波形生成 =====================
void Random_Update_Wave(void)
{
    uint8_t wave_type = rand() % 3;
    uint16_t rand_freq = 10 + (rand() % 991);
    uint8_t rand_amp = 10 + (rand() % 91);

    switch (wave_type) {
    case WAVE_SIN:      Set_Sine_Wave(rand_freq, rand_amp); break;
    case WAVE_SQUARE:   Set_Square_Wave(rand_freq, rand_amp); break;
    case WAVE_TRIANGLE: Set_Triangle_Wave(rand_freq, rand_amp); break;
    default:            Set_Sine_Wave(rand_freq, rand_amp); break;
    }
}
// =============== 发送波形数据回屏幕 =============
void Send_WaveTable_To_Screen(int16_t *buffer)
{
    uint16_t i;
    uint8_t temp_value;
    uint16_t header_len;
    uint32_t index_fp = 0;
    uint8_t step = 0;

    step = 50;

    // 发送指令头 addt a.id,0,xxx
    const char *header_template = "addt a.id,0,200";
    header_len = 0;
    for (i = 0; header_template[i] != '\0'; i++) {
        tx_buffer[header_len++] = header_template[i];
    }

    for (i = 0; i < header_len; i++) {
        while (!(UCA0IFG & UCTXIFG));
        UCA0TXBUF = tx_buffer[i];
    }

    // 发送结束符 0xFF
    for (i = 0; i < 3; i++) {
        while (!(UCA0IFG & UCTXIFG));
        UCA0TXBUF = 0xFF;
    }
    __delay_cycles(245760);
    index_fp = 0;
    for (i = 0; i < TARGET_POINTS; i++) {
        index_fp += step;
        if(index_fp>=4095)  index_fp = 0;
        uint16_t dac_value = buffer[index_fp] + DC_BIAS;
        if (dac_value > 4095) dac_value = 4095;
        temp_value = (uint8_t)(((uint32_t)dac_value * 255) / 4095);

        while (!(UCA0IFG & UCTXIFG));
        UCA0TXBUF = temp_value;
    }

    // 结束帧
    __delay_cycles(2457600);

    // 更新控件显示参数
    uint8_t pos = 0;
    uint8_t tx_pos = 0;
    for(i=1;i<=9;i++){
        char temp_str1[8] = {0};
        char temp_str2[8] = {0};
        char temp_str3[8] = {0};
        pos = 0;
        tx_pos = 0;
        Unsigned_to_String(haruint[i-1].amp,temp_str1);
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, PREFIX_AMP);
        uart_tx_buf[pos++] = '0' + i;
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, ".val=");
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, temp_str1);
        uart_tx_buf[pos++] = '0';
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        for(tx_pos = 0;tx_pos<pos;tx_pos++){
            while (!(UCA0IFG & UCTXIFG));
            UCA0TXBUF =uart_tx_buf[tx_pos];
        }

        pos = 0;
        tx_pos = 0;
        Unsigned_to_String(haruint[i-1].phase,temp_str2);
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, PREFIX_PHASE);
        uart_tx_buf[pos++] = '0' + i;
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, ".val=");
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, temp_str2);
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        for(tx_pos = 0;tx_pos<pos;tx_pos++){
            while (!(UCA0IFG & UCTXIFG));
            UCA0TXBUF =uart_tx_buf[tx_pos];
        }

        pos = 0;
        tx_pos = 0;
        Unsigned_to_String(haruint[i-1].amp,temp_str3);
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, PREFIX_j);
        uart_tx_buf[pos++] = '0' + (i-1);
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, ".val=");
        pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, temp_str3);
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        uart_tx_buf[pos++] = FRAME_END_FLAG;
        for(tx_pos = 0;tx_pos<pos;tx_pos++){
            while (!(UCA0IFG & UCTXIFG));
            UCA0TXBUF =uart_tx_buf[tx_pos];
        }
    }
}
void Send_FreqData_To_Screen(void)
{
    uint8_t pos = 0;
    uint8_t tx_pos = 0;
    char temp_str4[8] = {0};
    Unsigned_to_String(f_out,temp_str4);
    pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, PREFIX_FOUT);
    pos += SafeStrCat(uart_tx_buf + pos, UART_SEND_BUF_SIZE - pos, temp_str4);
    uart_tx_buf[pos++] = FRAME_END_FLAG;
    uart_tx_buf[pos++] = FRAME_END_FLAG;
    uart_tx_buf[pos++] = FRAME_END_FLAG;
    for(tx_pos = 0;tx_pos<pos;tx_pos++){
        while (!(UCA0IFG & UCTXIFG));
        UCA0TXBUF =uart_tx_buf[tx_pos];
    }
}

// =============== 相位补偿 =============
uint32_t Phase_Comp(uint16_t freq)
{
    if (freq >= 9000) {
        return PHASE_COMP_TABLE[90]; 
    }
    if (freq < 1) {
        return 0UL;  
    }
    uint8_t index = freq / 100;
    return PHASE_COMP_TABLE[index];
}
