/////////////////////////////////////////////////////////////////////////////////////	 
//本程序电路只提供学习，项目参考使用，未经公司允许倒卖资料，商业使用等其他任何使用
//公司已申获知识产权证书，如有侵权行为本公司必将追究责任
//BMS电池管理开发板
//日期:2019/11/20
//版本:V1.2
//上海巴亿电子科技有限公司					  
/////////////////////////////////////////////////////////////////////////////////////

#include "led.h"
#include "timer.h"
#include "DataBase.h"

u8 Led_Run_Cpu(void)
{
	if(TaskTimePare.Tim500ms_flag==1)
	{
			LedRun_Set_Not();
	}
	return  gRET_OK;
}

void LedRun_Set_On(void)
{
   PBout(14)=0;
}

void LedRun_Set_Off(void)
{
	 PBout(14)=1;
}

void LedRun_Set_Not(void)
{
		//u8 gpio_vlue=0;
		PBout(14)=~PBout(14);
}






