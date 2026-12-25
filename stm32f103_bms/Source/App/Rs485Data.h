/////////////////////////////////////////////////////////////////////////////////////	 
//本程序电路只提供学习，项目参考使用，未经公司允许倒卖资料，商业使用等其他任何使用
//公司已申获知识产权证书，如有侵权行为本公司必将追究责任
//BMS电池管理开发板
//日期:2019/11/20
//版本:V1.2
//上海巴亿电子科技有限公司					  
/////////////////////////////////////////////////////////////////////////////////////

#ifndef __RS485DATA_H
#define __RS485DATA_H	 
#include "sys.h"

#define  OPER_ON  1
#define  OPER_OFF 0

extern u8 Bq769xx_Oper_EN;
extern u8 Bq769xx_Oper_Type;

typedef enum 
{
	COMM_MIN=0,
	COMM_DSG_ON =1,
	COMM_DSG_OFF=2,
	COMM_CHG_ON=3,
	COMM_CHG_OFF=4,
	COMM_CLEAR_ALERT=5,
	COMM_ENTER_SHIP=6,
	COMM_MAX=7,
}	eCOMM_TYPE;




void Rs485_Send_Test(void);
u16 Rs485_Read_Data(u8* resp_buf,u8 recvsize );


#endif


