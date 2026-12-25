/////////////////////////////////////////////////////////////////////////////////////	 
//本程序电路只提供学习，项目参考使用，未经公司允许倒卖资料，商业使用等其他任何使用
//公司已申获知识产权证书，如有侵权行为本公司必将追究责任
//BMS电池管理开发板
//日期:2019/11/20
//版本:V1.2
//上海巴亿电子科技有限公司					  
/////////////////////////////////////////////////////////////////////////////////////

#ifndef __BQ769XX_H
#define __BQ769XX_H	 
#include "sys.h"

#define BQ769xxAddr   0x08
#define SYS_STAT_RegAddr   0x00
#define CELLBAL1_RegAddr   0x01
#define CELLBAL2_RegAddr   0x02
#define CELLBAL3_RegAddr   0x03
#define SYS_CTRL1_RegAddr  0x04 
#define SYS_CTRL2_RegAddr  0x05
#define PROTECT1_RegAddr   0x06
#define PROTECT2_RegAddr   0x07
#define PROTECT3_RegAddr   0x08
#define OV_TRIP_RegAddr    0x09
#define UV_TRIP_RegAddr    0x0A
#define VC1_HI_RegAddr     0x0C
#define ADCGAIN1_RegAddr   0x50
#define ADCOFFSET_RegAddr 0x51
#define ADCGAIN2_RegAddr   0x59
#define   ADC_ENS     1
#define   ADC_DIS    0
#define   EXTE_TEMP_ON     1
#define   EXTE_TEMP_OFF    0
#define   ALARM_DELAY_ON   0
#define   ALARM_DELAY_OFF  1
#define   CC_CONTINU_DIS  0
#define   CC_CONTINU_EN   1
#define   CHG_O0N    1
#define   CHG_OFF   0
#define   DSG_O0N    1
#define   DSG_OFF   0
#define OCD_SCD_LOWER_RANGE   0
#define OCD_SCD_HIGH_RANGE    1
#define OV_THRESH_BASE	      0x2008
#define UV_THRESH_BASE	      0x1000
#define OV_THRESH_MAX         4700   
#define OV_THRESH_MIN         3150
#define UV_THRESH_MAX         3100   
#define UV_THRESH_MIN         1580
#define BATVOLTLSB            1532
#define TMEPVOLTLSB           382
#define CRUUVOLTLSB           844
/*---------Clear Alert Falg-------*/
#define OCD_CLE      0x01
#define SCD_CLE      0x02
#define OV_CLE       0x04
#define UV_CLE       0x08
#define OVRD_ALERT_CLE      0x10
#define DEVICE_XREADY_CLE   0x20
#define CC_READY_CLE   0x80
/*-------------------------------*/
#define  SYS_CELL_MAX       15    //????  
#define  SYS_TEMPEXT_MAX     3    //??????
#define  SYS_BALACELL_MAX    5    //????????
/*-------------------------------*/
#define  WAKE_TIME_OUT_1S      2   //500ms  period cycle ——>2s
/*-------------------------------*/

/*-------------------------------*/
#define  CC_OffEet_ValueN  47   
#define  CC_OffEet_ValueP  60   
/*-------------------------------*/

extern u8  VoltCellOffSet;
extern u32 VoltCellGainUV ;
extern u16 VoltCellGainMV;
extern u8  BQ769xx_Init_State;
extern u8 Bq769xx_Wake_EN;



typedef enum _ePCB_SEQ
{
	PCB_SEQ_INIT = 0,	
	PCB_SEQ_WAIT,	
	PCB_SEQ_CHK,					
	PCB_SEQ_SELECT,		
	PCB_SEQ_MAP,
	PCB_SEQ_SET,		
	PCB_SEQ_BALA_TIM,			
	PCB_SEQ_MAX				/*MAX SEQ*/
}	ePCB_SEQ;


typedef struct _Register_Group
{       
    union
    {
            struct
            {
                    u8 OCD		:1;
                    u8 SCD		:1;
                    u8 OV		:1;
                    u8 UV		:1;
                    u8 OVRD_ALERT	:1;
                    u8 DEVICE_XREADY	:1;
                    u8 WAKE		:1;
                    u8 CC_READY	:1;
            }StatusBit;
            u8 StatusByte;  
    }SysStatus;   
    
    union
    {
            struct
            {
                    u8 RSVD			:3;
                    u8 CB5			:1;
                    u8 CB4			:1;
                    u8 CB3			:1;
                    u8 CB2			:1;
                    u8 CB1			:1;
            }CellBal1Bit;
            u8 CellBal1Byte;
    }CellBal1;

    union
    {
            struct
            {
                    u8 RSVD			:3;
                    u8 CB10			:1;
                    u8 CB9			:1;
                    u8 CB8			:1;
                    u8 CB7			:1;
                    u8 CB6			:1;
            }CellBal2Bit;
            u8 CellBal2Byte;
    }CellBal2;

    union
    {
            struct
            {
                    u8 RSVD			:3;
                    u8 CB15			:1;
                    u8 CB14			:1;
                    u8 CB13			:1;
                    u8 CB12			:1;
                    u8 CB11			:1;
            }CellBal3Bit;
            u8 CellBal3Byte;
    }CellBal3;

    union
    {
            struct
            {
                    u8 SHUT_B		:1;
                    u8 SHUT_A		:1;
                    u8 RSVD1		:1;
                    u8 TEMP_SEL		:1;
                    u8 ADC_EN		:1;
                    u8 RSVD2		:2;
                    u8 LOAD_PRESENT	:1;
            }SysCtrl1Bit;
            u8 SysCtrl1Byte;
    }SysCtrl1;

    union
    {
            struct
            {
                    u8 CHG_ON		:1;
                    u8 DSG_ON		:1;
                    u8 WAKE_T		:2;
                    u8 WAKE_EN		:1;
                    u8 CC_ONESHOT	        :1;
                    u8 CC_EN		:1;
                    u8 DELAY_DIS		:1;
            }SysCtrl2Bit;
            u8 SysCtrl2Byte;
    }SysCtrl2;
    
    union
    {
            struct
            {
                    u8 SCD_THRESH	:3;
                    u8 SCD_DELAY		:2;
                    u8 RSVD		:2;
                    u8 RSNS		:1;
            }Protect1Bit;
            u8 Protect1Byte;
    }Protect1;

    union
    {
            struct
            {
                    u8 OCD_THRESH	:4;
                    u8 OCD_DELAY		:3;
                    u8 RSVD		:1;
            }Protect2Bit;
            u8 Protect2Byte;
    }Protect2;

    union
    {
            struct
            {
                    u8 RSVD		:4;
                    u8 OV_DELAY		:2;
                    u8 UV_DELAY		:2;
            }Protect3Bit;
            u8 Protect3Byte;
    }Protect3;

    u8 OVTrip;
    u8 UVTrip;
    u8 CCCfg;			//must be 0x19

    union
    {
            struct
            {

                    u8 VC1_HI;
                    u8 VC1_LO;  
            }VCell1Byte;
            unsigned short VCell1Word;
    }VCell1;

    union
    {
            struct
            {
									u8 VC2_HI;
									u8 VC2_LO;  
            }VCell2Byte;
            unsigned short VCell2Word;
    }VCell2;

    union
    {
            struct
            {
                    u8 VC3_HI;
                    u8 VC3_LO;
            }VCell3Byte;
            unsigned short VCell3Word;
    }VCell3;

    union
    {
            struct
            {
                    u8 VC4_HI;
                    u8 VC4_LO;
            }VCell4Byte;
            unsigned short VCell4Word;
    }VCell4;

    union
    {
            struct
            {
                    u8 VC5_HI;
                    u8 VC5_LO;
            }VCell5Byte;
            unsigned short VCell5Word;
    }VCell5;

    union
    {
            struct
            {
                    u8 VC6_HI;
                    u8 VC6_LO;
            }VCell6Byte;
            unsigned short VCell6Word;
    }VCell6;

    union
    {
            struct
            {
                    u8 VC7_HI;
                    u8 VC7_LO;
            }VCell7Byte;
            unsigned short VCell7Word;
    }VCell7;

    union
    {
            struct
            {
                    u8 VC8_HI;
                    u8 VC8_LO;
            }VCell8Byte;
            unsigned short VCell8Word;
    }VCell8;

    union
    {
            struct
            {
                    u8 VC9_HI;
                    u8 VC9_LO;
            }VCell9Byte;
            unsigned short VCell9Word;
    }VCell9;

    union
    {
            struct
            {
                    u8 VC10_HI;
                    u8 VC10_LO;
            }VCell10Byte;
            unsigned short VCell10Word;
    }VCell10;

    union
    {
            struct
            {
                    u8 VC11_HI;
                    u8 VC11_LO;
            }VCell11Byte;
            unsigned short VCell11Word;
    }VCell11;

    union
    {
            struct
            {
                    u8 VC12_HI;
                    u8 VC12_LO;
            }VCell12Byte;
            unsigned short VCell12Word;
    }VCell12;

    union
    {
            struct
            {
                    u8 VC13_HI;
                    u8 VC13_LO;
            }VCell13Byte;
            unsigned short VCell13Word;
    }VCell13;

    union
    {
            struct
            {
                    u8 VC14_HI;
                    u8 VC14_LO;
            }VCell14Byte;
            unsigned short VCell14Word;
    }VCell14;

    union
    {
            struct
            {
                    u8 VC15_HI;
                    u8 VC15_LO;
            }VCell15Byte;
            unsigned short VCell15Word;
    }VCell15;

    union
    {
            struct
            {
                    u8 BAT_HI;
                    u8 BAT_LO;
            }VBatByte;
            unsigned short VBatWord;
    }VBat;

    union
    {
            struct
            {
                    u8 TS1_HI;
                    u8 TS1_LO;
            }TS1Byte;
            unsigned short TS1Word;
    }TS1;

    union
    {
            struct
            {
                    u8 TS2_HI;
                    u8 TS2_LO;
            }TS2Byte;
            unsigned short TS2Word;
    }TS2;

    union
    {
            struct
            {
                    u8 TS3_HI;
                    u8 TS3_LO;
            }TS3Byte;
            unsigned short TS3Word;
    }TS3;

    union
    {
            struct
            {
                    u8 CC_HI;
                    u8 CC_LO;
            }CCByte;
            unsigned short CCWord;
    }CC;

    union
    {
            struct
            {
                    u8 RSVD1		:2;
                    u8 ADCGAIN_4_3	:2;
                    u8 RSVD2		:4;
            }ADCGain1Bit;
            u8 ADCGain1Byte;
    }ADCGain1;

    u8 ADCOffset;

    union
    {
            struct
            {
                    u8 RSVD		:5;
                    u8 ADCGAIN_2_0	:3;
            }ADCGain2Bit;
            u8 ADCGain2Byte;
    }ADCGain2;
}RegisterGroup;
extern  RegisterGroup  Bq769xxReg;

void  BQ769xx_Wake(void);
void BQ769xx_Init(void);
void BQ769xx_GetData(void);
void BQ769xx_GetConfig(void); 
u8 BQ769xx_DSGSET(u8 ONOFF);
u8 BQ769xx_CHGSET(u8 ONOFF);
u8 BQ769xx_STATE_GET(void);
u8 BQ769xx_CC_ONESHOT_SET(u8 ONOFF);
u16  LimitMaxMin(u16 InValue,u16 gMax,u16 gMin);
u8 BQ769xx_STAT_CLEAR(u8 statvalue);
u8 Enter_Ship_Mode(void);
u8 Balan_Pack_Check(void);
void BQ769xx_Oper_Comm(void);
void Power_Down(void);
void BQ769xx_Wake_Comm(void);


#endif




