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




#ifndef _SEEKFREE_UART_7725_h
#define _SEEKFREE_UART_7725_h

#include "sys.h"  

//#define OV7725_UART_W                   160
//#define OV7725_UART_H                   120

//#define OV7725_UART_SIZE                (OV7725_UART_W * OV7725_UART_H /8 )
//#define OV7725_UART_DMA_NUM             (OV7725_UART_SIZE )



#define OV7725_UART_W                   188
#define OV7725_UART_H                   40

#define OV7725_UART_SIZE                (OV7725_UART_W * OV7725_UART_H  )
#define OV7725_UART_DMA_NUM             (OV7725_UART_SIZE )

#define OV7725_UART_DMA_CH              DMA1_Channel4          //TIM触发DMA通道禁止随意修改
#define OV7725_UART_DMA_IRQN            DMA1_Channel4_IRQn     //DMA中断通道


#define OV7725_UART_COF_UART            USART2                 //小钻风配置串口
#define OV7725_UART_COF_UART_TX         UART2_TX_A2            //小钻风TX串口引脚
#define OV7725_UART_COF_UART_RX         UART2_RX_A3            //小钻风RX串口引脚

#define OV7725_UART_PCLK                A12                    //GPIO触发TIM引脚禁止随意修改

#define OV7725_UART_VSYNC_PIN           A1                     //场中断引脚
#define OV7725_UART_VSYNC_IRQN          EXTI1_IRQn             //中断号

//--------------------------------------------------------------------------------------------------
//        摄像头数据接口
//        GPIO_IDR_ADDR(2,0)
//        第一个参数2代表着使用C口，可以选择0、1、2、3分别对应GPIO_PIN(A,0)，GPIO_PIN(B,0)，GPIO_PIN(C,0)，GPIO_PIN(D,0)
//        第二个参数0代表着使用的是C0 - C7口,
//        可以选择0、1、2、3，分别对应的是    该端口的X0-X7，X8-X15，X16-X23，X24-X31(这里x代表的是第一个字母，比如现在的就是C0-C7)
//--------------------------------------------------------------------------------------------------
#define OV7725_UART_DATA_PIN            GPIO_IDR_ADDR(2, 0)

typedef enum
{
    OV7725_INIT     = 0x00,        
    OV7725_RESERVE,                
    OV7725_CONTRAST,                
    OV7725_FPS,                     
    OV7725_COL,                    
    OV7725_ROW,                     
    OV7725_CONFIG_FINISH,         

    OV7725_GET_WHO_AM_I= 0xEF,
    OV7725_GET_STATUS  = 0xF1,
    OV7725_GET_VERSION = 0xF2,

    OV7725_SET_ADDR    = 0xFE,
    OV7725_SET_DATA    = 0xFF,
}OV7725_CMD;



extern uint8_t ov7725_uart_image_bin[OV7725_UART_H][OV7725_UART_W/8];
extern uint8_t ov7725_uart_image_dec[OV7725_UART_H][OV7725_UART_W];
extern volatile uint8_t ov7725_uart_finish_flag;

extern uint8_t *camera_buffer_addr;

uint8_t ov7725_uart_init(void);
void seekfree_sendimg_7725(USART_TypeDef* uartn, void *imgaddr, uint32_t imgsize);
void ov7725_cof_uart_interrupt(void);
void ov7725_uart_dma(void);
void ov7725_uart_vsync(void);


#endif



