/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2018,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897(已满)  三群：824575535
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		小钻风(二值化摄像头)
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		MDK 5.24
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2020-01-03
 * @note		
					OV7725接线定义：
					------------------------------------
					模块管脚            单片机管脚
					TX                 UART2_RX_A3
					RX                 UART2_TX_A2
					VSY(场中断)         B0
					PCLK(像素中断)      A12
					HREF(行中断)		不需要
					D0-D7(数据口)       D0-D7
					------------------------------------
					默认分辨率       	160*120
					默认FPS             50帧
					------------------------------------
 ********************************************************************************************************************/



#include "delay.h"
#include "SEEKFREE_UART_7725.h"

uint8_t *camera_buffer_addr;
__align(4) uint8_t ov7725_uart_image_bin[OV7725_UART_H][OV7725_UART_W/8];
//uint8_t ov7725_uart_image_dec[OV7725_UART_H][OV7725_UART_W];


uint16_t OV7725_CFG[OV7725_CONFIG_FINISH][2]=
{
    {OV7725_RESERVE,           0},
    {OV7725_CONTRAST,       0x30},  //对比度0x00-0xff(改变这个值 间接实现阈值修改的效果)
    {OV7725_FPS,              50},  //帧率设置 只支持50 75 100 112 150
    {OV7725_COL,   OV7725_UART_W},  //只能是80 160 240 320 宽度和高度务必一一对应，例如宽度设置为80，高度只能设置为60。
    {OV7725_ROW,   OV7725_UART_H},  //只能是60 120 180 240

    {OV7725_INIT,              0}   //摄像头开始初始化
};


uint16_t OV7725_GET_CFG[OV7725_CONFIG_FINISH-1][2]=
{
    {OV7725_RESERVE,           0},
    {OV7725_CONTRAST,          0},
    {OV7725_FPS,               0},
    {OV7725_COL,               0},
    {OV7725_ROW,               0}
};

uint8_t   ov7725_uart_receive[3];
uint8_t   ov7725_uart_receive_num = 0;
uint8_t   ov7725_uart_receive_flag = 0;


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
    while((USARTx->SR & 0X40)==0);
    USARTx->DR = Data;
}


void uart_putbuff(USART_TypeDef* USARTx, uint8_t *Data, uint16_t len)
{
    while(len--)
        put_char(USARTx, *Data++);
}





//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风摄像头串口中断函数
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//  @note       该函数在ISR文件 串口3中断程序被调用
//-------------------------------------------------------------------------------------------------------------------
void ov7725_cof_uart_interrupt(void)
{
    ov7725_uart_receive[ov7725_uart_receive_num] = USART2->DR & 0x01FF;
    ov7725_uart_receive_num++;

    if(1==ov7725_uart_receive_num && 0XA5!=ov7725_uart_receive[0])  ov7725_uart_receive_num = 0;
    if(3 == ov7725_uart_receive_num)
    {
        ov7725_uart_receive_num = 0;
        ov7725_uart_receive_flag = 1;
    }
}



    
//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风摄像头场中断
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:                   在isr.c里面先创建对应的中断函数，然后调用该函数(之后别忘记清除中断标志位)
//-------------------------------------------------------------------------------------------------------------------
void ov7725_uart_vsync(void)
{
    if(ov7725_uart_finish_flag == 0)                              /*使用完成后,再采集*/
    {
        OV7725_UART_DMA_CH->CNDTR = OV7725_UART_SIZE;             //设置当前DMA传输的剩余数量，向下递减，该寄存器只能在DMA不工作时更改。
        OV7725_UART_DMA_CH->CCR |= DAC_CR_EN1;                    //开启DMA1
        TIM1->DIER |= TIM_DMA_Trigger;                            //使能TIM_DMA
    }
}

volatile uint8_t ov7725_uart_finish_flag = 0;
//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风摄像头DMA完成中断
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:                   在isr.c里面先创建对应的中断函数，然后调用该函数(之后别忘记清除中断标志位)
//-------------------------------------------------------------------------------------------------------------------
void ov7725_uart_dma(void)
{
    ov7725_uart_finish_flag = 1;                             //摄像头数据采集置1
    OV7725_UART_DMA_CH->CCR &= (uint16_t)(~DAC_CR_EN1);      //关闭DMA1
    TIM1->DIER &= (uint16_t)~TIM_DMA_Trigger;                //失能TIM_DMA
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风摄像头DMA初始化
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void ov7725_uart_dma_init(void)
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
    DMA_InitStructure.DMA_MemoryBaseAddr = (u32)camera_buffer_addr;      			//内存地址
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;              		//从外设到内存      	
    DMA_InitStructure.DMA_BufferSize = OV7725_UART_DMA_NUM/8;           				//BUFF大小

    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;  		//外设非增量模式
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;           		//存储器增量模式
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;	//外设数据宽度:32位
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;   		//存储器数据宽度 
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;                   		// 使用循环模式 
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
//  @brief      小钻风摄像头定时器捕获触发初始化
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void ov7725_uart_tim1_etr_init(void)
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
//  @brief      小钻风摄像头场中断初始化
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
void ov7725_uart_vsync_init(void)
{   
	EXTI_InitTypeDef EXTI_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	GPIO_InitTypeDef  GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;				
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD; 	
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		
	GPIO_Init(GPIOA, &GPIO_InitStructure);					
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);

	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA,GPIO_PinSource0);	//PB0对中断线0 开启引脚复用
 	   	 
	EXTI_InitStructure.EXTI_Line = EXTI_Line0;
	EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;	
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;  	//下降沿触发
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);								//根据EXTI_InitStruct中指定的参数初始化外设EXTI寄存器
	
	NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;			//使能按键所在的外部中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;	//抢占优先级0 
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;			//子优先级0 
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;				//使能外部中断通道
	NVIC_Init(&NVIC_InitStructure);  	  						//根据NVIC_InitStruct中指定的参数初始化外设NVIC寄存器
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风对摄像头内部寄存器进行写操作
//  @param      uartn   摄像头内部寄存器地址
//  @param      buff    需要写入的数据
//  @return     void
//  @since      v1.0
//  Sample usage:       调用该函数前请先初始化串口
//-------------------------------------------------------------------------------------------------------------------
void ov7725_set_all_config(USART_TypeDef* uartn, uint16_t buff[OV7725_CONFIG_FINISH-1][2])
{
    uint16_t temp, i;
    uint8_t  send_buffer[4];

    ov7725_uart_receive_flag = 0;

    for(i=0; i<OV7725_CONFIG_FINISH; i++)
    {
        send_buffer[0] = 0xA5;
        send_buffer[1] = buff[i][0];
        temp           = buff[i][1];
        send_buffer[2] = temp>>8;
        send_buffer[3] = (uint8_t)temp;

        uart_putbuff(uartn, send_buffer, 4);
        delay_ms(10);
    }


    while(!ov7725_uart_receive_flag)    delay_ms(1);
    ov7725_uart_receive_flag = 0;
    while((0xff != ov7725_uart_receive[1]) || (0xff != ov7725_uart_receive[2]))delay_ms(1);

}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风获取摄像头内部配置信息
//  @param      uartn   摄像头串口
//  @param      buff    需要读取的数据
//  @return     void
//  @since      v1.0
//  Sample usage:       调用该函数前请先初始化串口
//-------------------------------------------------------------------------------------------------------------------
void ov7725_get_all_config(USART_TypeDef* uartn, uint16_t buff[OV7725_CONFIG_FINISH-1][2])
{
    uint16_t temp, i;
    uint8_t  send_buffer[4];

    for(i=0; i<OV7725_CONFIG_FINISH-1; i++)
    {
        send_buffer[0] = 0xA5;
        send_buffer[1] = OV7725_GET_STATUS;
        temp           = buff[i][0];
        send_buffer[2] = temp>>8;
        send_buffer[3] = (uint8_t)temp;

        uart_putbuff(uartn, send_buffer,4);

        delay_ms(10);

        while(!ov7725_uart_receive_flag)    delay_ms(1);

        ov7725_uart_receive_flag = 0;

        buff[i][1] = ov7725_uart_receive[1]<<8 | ov7725_uart_receive[2];
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      获取摄像头固件版本
//  @param      uartn               选择使用的串口
//  @return     (uint16)camera_id   返回摄像头ID
//  @since      v1.0
//  Sample usage:           调用该函数前请先初始化摄像头配置串口
//-------------------------------------------------------------------------------------------------------------------
uint16_t ov7725_uart_get_id(USART_TypeDef* uartn)
{
    uint16_t temp;
    uint8_t  send_buffer[4];

    send_buffer[0] = 0xA5;
    send_buffer[1] = OV7725_GET_WHO_AM_I;
    temp           = 0;
    send_buffer[2] = temp>>8;
    send_buffer[3] = (uint8_t)temp;

    uart_putbuff(uartn, send_buffer, 4);

    while(!ov7725_uart_receive_flag)    delay_ms(1);
    ov7725_uart_receive_flag = 0;

    return ((uint16_t)(ov7725_uart_receive[1]<<8) | ov7725_uart_receive[2]);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      获取摄像头固件版本
//  @param      uartn       选择使用的串口
//  @return     uint16      版本号
//  @since      v1.0
//  Sample usage:           调用该函数前请先初始化摄像头配置串口
//-------------------------------------------------------------------------------------------------------------------
uint16_t ov7725_get_version(USART_TypeDef* uartn)
{
    uint16_t temp;
    uint8_t  send_buffer[4];
    send_buffer[0] = 0xA5;
    send_buffer[1] = OV7725_GET_STATUS;
    temp           = OV7725_GET_VERSION;
    send_buffer[2] = temp>>8;
    send_buffer[3] = (uint8_t)temp;

    uart_putbuff(uartn, send_buffer, 4);

    while(!ov7725_uart_receive_flag)    delay_ms(1);
    ov7725_uart_receive_flag = 0;

    return ((uint16_t)(ov7725_uart_receive[1]<<8) | ov7725_uart_receive[2]);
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
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=3 ;//抢占优先级3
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
//  @brief      新版小钻风初始化
//  @return     uint8       初始化结果
//  @since      v1.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
uint8_t ov7725_uart_init(void)
{
    camera_buffer_addr = ov7725_uart_image_bin[0];
    
    uart2_init(9600);
    
    //设置所有参数
    ov7725_uart_receive_flag = 0;
    ov7725_set_all_config(OV7725_UART_COF_UART, OV7725_CFG);
    //获取所有参数
    ov7725_uart_receive_flag = 0;
    ov7725_get_all_config(OV7725_UART_COF_UART, OV7725_GET_CFG);

    //DMA初始化
    ov7725_uart_dma_init();
    //GPIO触发定时器初始化,PLCK引脚初始化
    ov7725_uart_tim1_etr_init();
    //VSYNC初始化
    ov7725_uart_vsync_init();

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风摄像头未解压图像发送至上位机查看图像
//  @param      *imgaddr            压缩图像数据地址
//  @param      *imgsize            图像大小(直接填写OV7725_UART_SIZE)
//  @return     void
//  @since      v1.0
//  Sample usage:                   调用该函数前请先初始化串口
//-------------------------------------------------------------------------------------------------------------------
void seekfree_sendimg_7725(USART_TypeDef* uartn, void *imgaddr, uint32_t imgsize)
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

//-------------------------------------------------------------------------------------------------------------------
//  @brief      小钻风摄像头数据解压函数
//  @param      *data1              源地址
//  @param      *data2              目的地址
//  @return     void
//  @since      v1.0
//  Sample usage:                   Image_Decompression(da1,dat2[0]);//将一维数组dat1的内容解压到二维数组dat2里.
//-------------------------------------------------------------------------------------------------------------------
//void Image_Decompression(uint8 *data1,uint8 *data2)
//{
//    uint8  temp[2] = {0,255};
//    uint16_t lenth = OV7725_UART_SIZE;
//    uint8  i = 8;


//    while(lenth--)
//    {
//        i = 8;
//        while(i--)
//        {
//            *data2++ = temp[(*data1 >> i) & 0x01];
//        }
//        data1++;
//    }
//}




//-------------------------------------------------------------------------------------------------------------------
//  @brief      外部中断服务函数
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:				这里是PB0 ，场中断触发
//-------------------------------------------------------------------------------------------------------------------
void EXTI0_IRQHandler(void)
{
	if(SET == EXTI_GetITStatus(EXTI_Line0))
    {
		ov7725_uart_vsync();
    }
    EXTI_ClearITPendingBit(EXTI_Line0);//清除LINE8上的中断标志位  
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
        ov7725_uart_dma();
    }
	
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      串口2中断服务函数
//  @param      NULL
//  @return     void
//  @since      v1.0
//  Sample usage:					
//-------------------------------------------------------------------------------------------------------------------
void USART2_IRQHandler(void)                	//串口1中断服务程序
{
    if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)  //接收中断(接收到的数据必须是0x0d 0x0a结尾)
    {
        ov7725_cof_uart_interrupt();
    }   		 
} 
