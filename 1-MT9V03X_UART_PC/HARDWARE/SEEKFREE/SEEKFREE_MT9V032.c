/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2018,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897(已满)  三群：824575535
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		总钻风
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		MDK 5.24
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2023-05-14
 * @note
					摄像头接线定义：
					------------------------------------
					模块管脚            单片机管脚
					TX                 UART2_RX_A3
					RX                 UART2_TX_A2
					VSY(场中断)         E11
					PCLK(像素中断)      A12
					HREF(行中断)		不需要
					D0-D7(数据口)       B0-B7
					------------------------------------
					默认分辨率       	160*120
					默认FPS             50帧
					------------------------------------
 ********************************************************************************************************************/

#include "SEEKFREE_MT9V032.h"
#include "SEEKFREE_IIC.h"
#include "SEEKFREE_MT9V03X_CONFIG.h"
#include "delay.h"


volatile uint8_t mt9v03x_finish_flag = 0;                                                 // 一场图像采集完成标志位
 __attribute__((aligned (4))) uint8_t mt9v03x_image[MT9V03X_H][MT9V03X_W];

static uint16_t mt9v03x_version = 0x00;


static uint8_t mt9v03x_uart_receive[3];
static uint8_t mt9v03x_receive_num = 0;
static volatile uint8_t mt9v03x_uart_receive_flag = 0;


// 需要配置到摄像头的数据 不允许在这修改参数
static int16_t mt9v03x_set_confing_buffer[MT9V03X_CONFIG_FINISH][2] =
{
    {MT9V03X_INIT,              0},                                             // 摄像头开始初始化

    {MT9V03X_AUTO_EXP,          MT9V03X_AUTO_EXP_DEF},                          // 自动曝光设置
    {MT9V03X_EXP_TIME,          MT9V03X_EXP_TIME_DEF},                          // 曝光时间
    {MT9V03X_FPS,               MT9V03X_FPS_DEF},                               // 图像帧率
    {MT9V03X_SET_COL,           MT9V03X_W},                                     // 图像列数量
    {MT9V03X_SET_ROW,           MT9V03X_H},                                     // 图像行数量
    {MT9V03X_LR_OFFSET,         MT9V03X_LR_OFFSET_DEF},                         // 图像左右偏移量
    {MT9V03X_UD_OFFSET,         MT9V03X_UD_OFFSET_DEF},                         // 图像上下偏移量
    {MT9V03X_GAIN,              MT9V03X_GAIN_DEF},                              // 图像增益
    {MT9V03X_PCLK_MODE,         MT9V03X_PCLK_MODE_DEF},                         // 像素时钟模式
};

// 从摄像头内部获取到的配置数据 不允许在这修改参数
static int16_t mt9v03x_get_confing_buffer[MT9V03X_CONFIG_FINISH - 1][2] =
{
    {MT9V03X_AUTO_EXP,          0},                                             // 自动曝光设置
    {MT9V03X_EXP_TIME,          0},                                             // 曝光时间
    {MT9V03X_FPS,               0},                                             // 图像帧率
    {MT9V03X_SET_COL,           0},                                             // 图像列数量
    {MT9V03X_SET_ROW,           0},                                             // 图像行数量
    {MT9V03X_LR_OFFSET,         0},                                             // 图像左右偏移量
    {MT9V03X_UD_OFFSET,         0},                                             // 图像上下偏移量
    {MT9V03X_GAIN,              0},                                             // 图像增益
    {MT9V03X_PCLK_MODE,         0},                                             // 像素时钟模式命令 PCLK模式 < 仅总钻风 MT9V034 V1.5 以及以上版本支持该命令 >
};



void system_delay_ms(uint16_t ms)
{

    extern void delay_ms(uint16_t nms);
    delay_ms(ms);

}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      MT9V032摄像头串口中断函数
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//  @note       该函数在ISR文件 串口3中断程序被调用
//-------------------------------------------------------------------------------------------------------------------
void mt9v032_cof_uart_interrupt(void)
{
    mt9v03x_uart_receive[mt9v03x_receive_num] = USART_ReceiveData(MT9V03X_COF_UART);
    mt9v03x_receive_num++;

    if(1 == mt9v03x_receive_num && 0XA5 != mt9v03x_uart_receive[0])  mt9v03x_receive_num = 0;
    if(3 == mt9v03x_receive_num)
    {
        mt9v03x_receive_num = 0;
        mt9v03x_uart_receive_flag = 1;
    }

}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      串口2中断服务程序
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void USART2_IRQHandler(void)
{
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)  //接收中断(接收到的数据必须是0x0d 0x0a结尾)
    {
        mt9v032_cof_uart_interrupt();
    }
}



//-------------------------------------------------------------------------------------------------------------------
//  @brief      串口输出8位数据
//  @param      USARTx			串口号
//  @param      Data			8位数据
//  @return     void
//  @since      v1.0
//  Sample usage:				调用该函数前请先初始化串口
//-------------------------------------------------------------------------------------------------------------------
void put_char(USART_TypeDef* USARTx, uint8_t Data)
{
    while((USARTx->SR & 0X40) == 0);
    USARTx->DR = Data;
}


void uart_putbuff(USART_TypeDef* USARTx, uint8_t* Data, uint16_t len)
{
    while(len--)
        put_char(USARTx, *Data++);
}

void uart_write_buffer(USART_TypeDef* USARTx, uint8_t* Data, uint16_t len)
{
    uart_putbuff(USARTx, Data, len);

}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      串口2初始化
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void uart2_init(uint32_t bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//使能GPIOA时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);	//使能USART2时钟


    //UART2_TX_A2   GPIOA.9
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2; //PA.9
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//复用推挽输出
    GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化GPIOA.9

    //UART2_RX_A3	  GPIOA.10初始化
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;//PA10
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//浮空输入
    GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化GPIOA.10

    //Usart2 NVIC 配置
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3 ; //抢占优先级3
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;		//子优先级3
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
    NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

    //USART 初始化设置

    USART_InitStructure.USART_BaudRate = bound;//串口波特率
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式

    USART_Init(USART2, &USART_InitStructure); //初始化串口1
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);//开启串口接受中断
    USART_Cmd(USART2, ENABLE);                    //使能串口1
}



//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取摄像头固件版本
// 参数说明     void
// 返回参数     uint16_t          0-获取错误 N-版本号
// 使用示例     mt9v03x_get_version();                          // 调用该函数前请先初始化串口
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint16_t mt9v03x_get_version(void)
{
    uint16_t temp = 0;
    uint8_t  uart_buffer[4];
    uint16_t timeout_count = 0;
    uint16_t return_value = 0;
//    uint32_t uart_buffer_index = 0;

    mt9v03x_uart_receive_flag = 0;

    uart_buffer[0] = 0xA5;
    uart_buffer[1] = MT9V03X_GET_STATUS;
    temp = MT9V03X_GET_VERSION;
    uart_buffer[2] = temp >> 8;
    uart_buffer[3] = (uint8_t)temp;
    uart_write_buffer(MT9V03X_COF_UART, uart_buffer, 4);

    do
    {
        if(mt9v03x_uart_receive_flag)
        {
            return_value = mt9v03x_uart_receive[1] << 8 | mt9v03x_uart_receive[2];
            break;
        }
        system_delay_ms(1);
    }
    while((MT9V03X_INIT_TIMEOUT > timeout_count ++));


    return return_value;
}


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     配置摄像头内部配置信息
// 参数说明     buff            发送配置信息的地址
// 返回参数     uint8_t           1-失败 0-成功
// 使用示例     mt9v03x_set_config(mt9v03x_set_confing_buffer);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8_t mt9v03x_set_config(int16_t buff[MT9V03X_CONFIG_FINISH][2])
{
    uint8_t return_state = 1;
    uint8_t  uart_buffer[4];
    uint16_t temp = 0;
    uint16_t timeout_count = 0;
    uint32_t loop_count = 0;
//    uint32_t uart_buffer_index = 0;

    mt9v03x_uart_receive_flag = 0;

    switch(mt9v03x_version)
    {
    case 0x0230:
        loop_count = MT9V03X_PCLK_MODE;
        break;
    default:
        loop_count = MT9V03X_GAIN;
        break;
    }
    // 设置参数  具体请参看问题锦集手册
    // 开始配置摄像头并重新初始化
    for(; MT9V03X_SET_DATA > loop_count; loop_count --)
    {
        uart_buffer[0] = 0xA5;
        uart_buffer[1] = buff[loop_count][0];
        temp = buff[loop_count][1];
        uart_buffer[2] = temp >> 8;
        uart_buffer[3] = (uint8_t)temp;
        uart_write_buffer(MT9V03X_COF_UART, uart_buffer, 4);

        system_delay_ms(2);
    }

    do
    {
        if(mt9v03x_uart_receive_flag)
        {
            return_state = 0;
            break;
        }
        system_delay_ms(1);
    }
    while(MT9V03X_INIT_TIMEOUT > timeout_count ++);
    // 以上部分对摄像头配置的数据全部都会保存在摄像头上51单片机的eeprom中
    // 利用set_exposure_time函数单独配置的曝光数据不存储在eeprom中
    return return_state;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取摄像头内部配置信息
// 参数说明     buff            接收配置信息的地址
// 返回参数     uint8_t           1-失败 0-成功
// 使用示例     mt9v03x_get_config(mt9v03x_get_confing_buffer);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8_t mt9v03x_get_config(int16_t buff[MT9V03X_CONFIG_FINISH - 1][2])
{
    uint8_t return_state = 0;
    uint8_t  uart_buffer[4];
    uint16_t temp = 0;
    uint16_t timeout_count = 0;
    uint32_t loop_count = 0;
//    uint32_t uart_buffer_index = 0;

    mt9v03x_uart_receive_flag = 0;

    switch(mt9v03x_version)
    {
    case 0x0230:
        loop_count = MT9V03X_PCLK_MODE;
        break;
    default:
        loop_count = MT9V03X_GAIN;
        break;
    }

    for(loop_count = loop_count - 1; 1 <= loop_count; loop_count --)
    {
        if((0x0230 > mt9v03x_version) && (MT9V03X_PCLK_MODE == buff[loop_count][0]))
        {
            continue;
        }
        uart_buffer[0] = 0xA5;
        uart_buffer[1] = MT9V03X_GET_STATUS;
        temp = buff[loop_count][0];
        uart_buffer[2] = temp >> 8;
        uart_buffer[3] = (uint8_t)temp;
        uart_write_buffer(MT9V03X_COF_UART, uart_buffer, 4);

        timeout_count = 0;
        do
        {
            if(mt9v03x_uart_receive_flag)
            {
                return_state = 0;
                break;
            }
            system_delay_ms(1);
        }
        while(MT9V03X_INIT_TIMEOUT > timeout_count ++);


        if(MT9V03X_INIT_TIMEOUT < timeout_count)                                // 超时
        {
            return_state = 1;
            break;
        }
    }
    return return_state;
}

uint32_t xxx;
//-------------------------------------------------------------------------------------------------------------------
//  @brief      总钻风摄像头DMA初始化
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void mt9v03x_uart_dma_init(void)
{
    DMA_InitTypeDef DMA_InitStructure;
    GPIO_InitTypeDef  GPIO_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	//8位数据引脚初始化
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);//使能GPIOD时钟
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_4|GPIO_Pin_5|GPIO_Pin_6|GPIO_Pin_7; 
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//上拉输入
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;//100M
    GPIO_Init(GPIOB, &GPIO_InitStructure);//初始化GPIOD

	
	/* 配置 DMA  */
 	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);	
	DMA_DeInit(DMA1_Channel4);
	
   
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&GPIOB->IDR;       		//外设地址
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t )mt9v03x_image;      			//内存地址
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;              		//从外设到内存      	
    DMA_InitStructure.DMA_BufferSize = MT9V03X_H * MT9V03X_W;           				//BUFF大小

    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;  		//外设非增量模式
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;           		//存储器增量模式
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;	//外设数据宽度:32位
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;   		//存储器数据宽度 
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular;                   		// 使用循环模式 
    DMA_InitStructure.DMA_Priority = DMA_Priority_VeryHigh;             	//高优先级
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;                			//非内存到内存
    DMA_Init(DMA1_Channel4, &DMA_InitStructure);							//初始化DMA Stream
	
	/* DMA中断开启  */
	DMA_ITConfig(DMA1_Channel4,DMA_IT_TC,ENABLE);							//DMA传输完成中断
	NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel4_IRQn;				//使能按键所在的外部中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;				//抢占优先级0 
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;						//子优先级0 
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;							//使能外部中断通道
	NVIC_Init(&NVIC_InitStructure);  	  									//根据NVIC_InitStruct中指定的参数初始化外设NVIC寄存器


}



//-------------------------------------------------------------------------------------------------------------------
//  @brief      总钻风摄像头定时器捕获触发初始化
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void mt9v03x_uart_tim1_etr_init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;

	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1 | RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE); //时钟使能

	//PA12 PCLK
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;				 
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD; 	
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		 
	GPIO_Init(GPIOA, &GPIO_InitStructure);	
	
    TIM_Cmd(TIM1,DISABLE);
	TIM_TimeBaseStructure.TIM_Period = 0XFFFF; //设置在下一个更新事件装入活动的自动重装载寄存器周期的值	 计数到5000为500ms
	TIM_TimeBaseStructure.TIM_Prescaler =0; //设置用来作为TIMx时钟频率除数的预分频值  10Khz的计数频率  
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; //设置时钟分割:TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;  //TIM向上计数模式
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure); //根据TIM_TimeBaseInitStruct中指定的参数初始化TIMx的时间基数单位
    
    TIM_ETRClockMode1Config(TIM1, TIM_ExtTRGPSC_OFF, TIM_ExtTRGPolarity_NonInverted, 0x00);
    TIM_SelectInputTrigger(TIM1, TIM_TS_ETRF);
    TIM_SelectSlaveMode(TIM1, TIM_SlaveMode_Reset);                   //TIM从模式：触发信号的上升沿重新初始化计数器和触发寄存器的更新事件
    TIM_SelectMasterSlaveMode(TIM1, TIM_MasterSlaveMode_Enable);      //启动定时器的被动触发
    
 
    TIM_DMACmd(TIM1, TIM_DMA_Trigger, ENABLE);                        //使能TIM_DMA
}



//-------------------------------------------------------------------------------------------------------------------
//  @brief      总钻风摄像头场中断初始化
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void mt9v03x_uart_vsync_init(void)
{   
	EXTI_InitTypeDef EXTI_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	GPIO_InitTypeDef  GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;				
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD; 	
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		
	GPIO_Init(GPIOE, &GPIO_InitStructure);					
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE,ENABLE);

	GPIO_EXTILineConfig(GPIO_PortSourceGPIOE,GPIO_PinSource11);	//PB0对中断线0 开启引脚复用
 	   	 
	EXTI_InitStructure.EXTI_Line = EXTI_Line11;
	EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;	
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;  	//下降沿触发
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);								//根据EXTI_InitStruct中指定的参数初始化外设EXTI寄存器
	
	NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;			//使能按键所在的外部中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;	//抢占优先级0 
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;			//子优先级0 
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;				//使能外部中断通道
	NVIC_Init(&NVIC_InitStructure);  	  						//根据NVIC_InitStruct中指定的参数初始化外设NVIC寄存器
}



   
//-------------------------------------------------------------------------------------------------------------------
//  @brief      总钻风摄像头场中断
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:                   在isr.c里面先创建对应的中断函数，然后调用该函数(之后别忘记清除中断标志位)
//-------------------------------------------------------------------------------------------------------------------
void mt9v03x_uart_vsync(void)
{
    //if(mt9v03x_finish_flag == 0)                              /*使用完成后,再采集*/
    {
        MT9V03X_UART_DMA_CH->CNDTR = MT9V03X_IMAGE_SIZE;             //设置当前DMA传输的剩余数量，向下递减，该寄存器只能在DMA不工作时更改。
        MT9V03X_UART_DMA_CH->CCR |= DAC_CR_EN1;                    //开启DMA1
        TIM1->DIER |= TIM_DMA_Trigger;                            //使能TIM_DMA
    }
}

volatile uint8_t ov7725_uart_finish_flag = 0;
//-------------------------------------------------------------------------------------------------------------------
//  @brief      总钻风摄像头DMA完成中断
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:                   在isr.c里面先创建对应的中断函数，然后调用该函数(之后别忘记清除中断标志位)
//-------------------------------------------------------------------------------------------------------------------
void mt9v03x_uart_dma(void)
{
    mt9v03x_finish_flag = 1;                             //摄像头数据采集置1
    MT9V03X_UART_DMA_CH->CCR &= (uint16_t)(~DAC_CR_EN1);      //关闭DMA1
    TIM1->DIER &= (uint16_t)~TIM_DMA_Trigger;                //失能TIM_DMA
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      外部中断服务函数
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:				这里是PB0 ，场中断触发
//-------------------------------------------------------------------------------------------------------------------
void EXTI15_10_IRQHandler(void)
{
	if(SET == EXTI_GetITStatus(EXTI_Line11))
    {
		mt9v03x_uart_vsync();
    }
    EXTI_ClearITPendingBit(EXTI_Line11);//清除LINE8上的中断标志位  
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      DMA中断服务函数
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:					
//-------------------------------------------------------------------------------------------------------------------
void DMA1_Channel4_IRQHandler(void) 
{    
    if(SET == DMA_GetFlagStatus(DMA1_FLAG_TC4))
    {
        DMA_ClearFlag(DMA1_FLAG_TC4);
        mt9v03x_uart_dma();
    }
	
}



//-------------------------------------------------------------------------------------------------------------------
// 函数简介     MT9V03X 摄像头初始化
// 参数说明     void
// 返回参数     uint8_t           1-失败 0-成功
// 使用示例     zf_log(mt9v03x_init(), "mt9v03x init error");
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8_t mt9v03x_init(void)
{
    uint8_t return_state = 0;

    do
    {
        // 等待摄像头上电初始化成功
        system_delay_ms(1000);    	// 延时1秒                                          	 

        // 尝试使用IIC进行初始化，如果初始化不成功，就会执行串口初始化
        simiic_init();
        // mt9v03x_set_config_sccb 返回值1代表失败，返回0代表成功
        // mt9v03x_set_config_sccb 这个函数已经被封装成lib，不对外提供。
        if(mt9v03x_set_config_sccb(mt9v03x_set_confing_buffer) == 0)
        {
            break;
        }
        else
        {
			system_delay_ms(200);    	
            uart2_init(9600);
            mt9v03x_version = mt9v03x_get_version();

            if(mt9v03x_set_config(mt9v03x_set_confing_buffer))
            {
                // 如果程序在输出了断言信息 并且提示出错位置在这里
                // 那么就是串口通信出错并超时退出了
                // 检查一下接线有没有问题 如果没问题可能就是坏了

                return_state = 1;
                break;
            }

            // 获取配置便于查看配置是否正确
            if(mt9v03x_get_config(mt9v03x_get_confing_buffer))
            {
                // 如果程序在输出了断言信息 并且提示出错位置在这里
                // 那么就是串口通信出错并超时退出了
                // 检查一下接线有没有问题 如果没问题可能就是坏了

                return_state = 1;
                break;
            }
        }
    }
    while(0);

	//DMA初始化
    mt9v03x_uart_dma_init();
    //GPIO触发定时器初始化,PLCK引脚初始化
    mt9v03x_uart_tim1_etr_init();
    //VSYNC初始化
    mt9v03x_uart_vsync_init();
	
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      总钻风摄像头未解压图像发送至上位机查看图像
//  @param      *imgaddr            压缩图像数据地址
//  @param      *imgsize            图像大小(直接填写OV7725_UART_SIZE)
//  @return     void
//  @since      v1.0
//  Sample usage:                   调用该函数前请先初始化串口
//-------------------------------------------------------------------------------------------------------------------
void seekfree_sendimg_mt9v03x(USART_TypeDef* uartn, void *imgaddr, uint32_t imgsize)
{
    uint32_t i;
    put_char(uartn,0x00);
    put_char(uartn,0xff);
    put_char(uartn,0x01);
    put_char(uartn,0x01);
    for(i=0; i<(imgsize); i++)
    {
        put_char(uartn,((uint8_t*)(imgaddr))[i]);
    }
}

