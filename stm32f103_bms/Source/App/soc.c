#include "soc.h"
#include "stm32f10x.h"
#include "timer.h"
#include "DataBase.h"
#include "ConfigPara.h"
#include <stdlib.h>


#define TEMP_CAP_RATE_LIMITH_HIGH   1050
#define TEMP_CAP_RATE_LIMITL_LOW    750
#define SOC_LIMIT_MAX    1000
#define CNT_H_200MS_NUM    18000  //60*60*5
#define STANBY_OCV_TIME   6000  //20min*60s*5=6000

static u8 soc_ovp_flag = TRUE;
static u8 soc_uvp_flag = TRUE;
static  u16  stanby_ocv_cnt=0;
static void batt_temp_full_cap(void);
static u16 rate_limit_max_min(u16 rate_value);
static void batt_ocvsoc_calcua_soc(void);
static u16  Seeka_OcvSoc_Table(u16 SingleVolt,const u16 *OcvTable );
static void batt_AHinte_calcua_soc(void);

const u16 OCV_Table[100]= 
{  
		4194,4171,4155,4142,4132,4124,4117,4111,4106,4100, // 100%~91%
		4095,4089,4082,4074,4066,4056,4047,4036,4027,4016, // 90%~81% 
		4005,3995,3984,3974,3964,3954,3945,3936,3926,3918, // 80%~71% 
		3909,3900,3892,3883,3869,3856,3846,3836,3826,3815, // 70%~61% 
		3805,3793,3782,3770,3758,3746,3734,3723,3712,3702, // 60%~51% 
		3692,3683,3675,3667,3660,3654,3648,3643,3638,3633, // 50%~41% 
		3628,3624,3619,3615,3611,3607,3603,3597,3591,3586, // 40%~31% 
		3582,3577,3573,3568,3563,3557,3552,3546,3540,3533, // 30%~21% 
		3526,3518,3510,3501,3492,3482,3473,3461,3449,3436, // 20%~11% 
		3423,3409,3397,3387,3380,3371,3363,3353,3340,3292  // 10%~1% 
};


void  batt_cap_ocvsoc_init(void)
{
	 gBMSData.BattPar.SOCSys = 1000;
	
	 gBMSData.PackCap.pack_rated_cap=gBMSConfig.Type.CapaRate*gBMSConfig.Type.CellNum_Par*CNT_H_200MS_NUM;  //电池标称容量 单位   10mA/200ms
	
	 gBMSData.PackCap.pack_real_cap=gBMSData.PackCap.pack_rated_cap;    //实际容量=额定容量    单位   10mA/200ms 
	 
	 gBMSData.PackCap.pack_rem_cap=gBMSData.PackCap.pack_real_cap*gBMSData.BattPar.SOCSys/1000;     //电池实时剩余容量     单位   10mA/200ms 
}

u8 Batt_soc_check(void)
{
		u8 ret=gRET_OK;
		static u8 wait_tim_cnt = 5;
	
		if(TaskTimePare.Tim200ms_flag != 1)
		{
				return gRET_NG;
		}
		
		if(wait_tim_cnt > 0)
		{
				wait_tim_cnt--;
				return gRET_NG;
		}
		
		batt_temp_full_cap();
		batt_ocvsoc_calcua_soc();
		batt_AHinte_calcua_soc();
		
		return  ret;
}


static void batt_temp_full_cap(void)
{
		u8  ratio=0;
		u8  updata_flag=0;
		u16  temp_rate=0;
		static i16 temp_last=0;
	
		if( gBMSData.BattPar.TempPackMin>=250)                             
    {
      ratio=1;
    }
    else if((gBMSData.BattPar.TempPackMin<250)&&(gBMSData.BattPar.TempPackMin>=100))      //
    {   ratio=2;
    }
    else if((gBMSData.BattPar.TempPackMin<100)&&(gBMSData.BattPar.TempPackMin>=0))      
    {   ratio=3;
    }
    else if((gBMSData.BattPar.TempPackMin<-10)&&(gBMSData.BattPar.TempPackMin>=-200))     //
    {   ratio=4;
    }
    else if((gBMSData.BattPar.TempPackMin<-200)&&(gBMSData.BattPar.TempPackMin>=-300))    //
    {   ratio=5;
    }
		else    // 
    {   
				ratio=6;                                         
    }
		
		if( gBMSData.BattPar.TempPackMin>temp_last)
		{
				if((gBMSData.BattPar.TempPackMin-temp_last)>=10 )
				{
						updata_flag=1;
						temp_last=gBMSData.BattPar.TempPackMin;
				}
		}
		else
		{
				if((temp_last-gBMSData.BattPar.TempPackMin)>=10 )
				{
						updata_flag=1;
						temp_last=gBMSData.BattPar.TempPackMin;
				}
		}
		
		if(updata_flag == 1  )
		{
				updata_flag = 0;
				temp_rate=1000+ratio*(gBMSData.BattPar.TempPackMin-250)/10;
				temp_rate=rate_limit_max_min(temp_rate);
			
				gBMSData.PackCap.pack_real_cap=gBMSData.PackCap.pack_rated_cap*temp_rate/1000;      //电池衰减后的实际容量  单位   10mA/200ms 
				gBMSData.PackCap.pack_rem_cap=gBMSData.PackCap.pack_real_cap*gBMSData.BattPar.SOCSys/1000;
		}
}

static u16 rate_limit_max_min(u16 rate_value)
{
		u16 ret_value=0;
	
		if(rate_value> TEMP_CAP_RATE_LIMITH_HIGH )
		{
				ret_value=TEMP_CAP_RATE_LIMITH_HIGH;
		}
		else if(rate_value<TEMP_CAP_RATE_LIMITL_LOW)
		{
				ret_value=TEMP_CAP_RATE_LIMITL_LOW;
		}
		else
		{
				ret_value=rate_value;
		}
		
		return ret_value;
}

static void batt_ocvsoc_calcua_soc(void)
{
		static u8 soc_flag = 1;
	
		if(soc_flag == 1)
		{
				soc_flag = 0;
				gBMSData.BattPar.SOCSys = Seeka_OcvSoc_Table(gBMSData.BattPar.VoltCellMin, OCV_Table);
				gBMSData.PackCap.pack_rem_cap =gBMSData.PackCap.pack_real_cap*gBMSData.BattPar.SOCSys/1000;
				return;
		}
		
		if(gBMSData.Sys_Mod.sys_mode != SYS_MODE_STANDBY)
		{
			  stanby_ocv_cnt = 0;
				return ;
		}
		if(stanby_ocv_cnt++ >= STANBY_OCV_TIME)
		{
				stanby_ocv_cnt = 0;
				gBMSData.BattPar.SOCSys = Seeka_OcvSoc_Table(gBMSData.BattPar.VoltCellMin, OCV_Table);
				gBMSData.PackCap.pack_rem_cap =gBMSData.PackCap.pack_real_cap*gBMSData.BattPar.SOCSys/1000;
		}
}


static u16  Seeka_OcvSoc_Table(u16 SingleVolt,const u16 *OcvTable ) 
{
    u16 SocVale=0;
    u8 TopVale=0;
    u8 MidVale=49;
    u8 BotVale=99;

    while(TopVale<BotVale) 
    {
       if(SingleVolt<=OcvTable[MidVale]) 
       {  
           TopVale= MidVale+1;
       } 
       else 
       {   BotVale= MidVale-1;
       } 
       MidVale =(TopVale+BotVale)/2;
    }
    
    if((MidVale!=0)&&(MidVale!=99)) 
    {
        if(SingleVolt<OcvTable[MidVale]) 
        {   
               SocVale=MidVale*10+(( OcvTable[MidVale]-SingleVolt)*10)/ (OcvTable[MidVale]- OcvTable[MidVale+1]);
        }
        else  if(SingleVolt>OcvTable[MidVale]) 
        {    
              SocVale=MidVale*10-(( SingleVolt-OcvTable[MidVale])*10)/ (OcvTable[MidVale-1]-OcvTable[MidVale]); 
        }
        else
        {     
             SocVale=MidVale*10;
        }
    }
    else
    {     
         SocVale=MidVale*10;
    }

    return  1000-SocVale;
}

static void batt_AHinte_calcua_soc(void)
{

		u16 curr_value = 0;

		if((gBMSData.Sys_Mod.sys_mode == SYS_MODE_CHARGE) && (soc_uvp_flag == FALSE))
		{
				soc_uvp_flag = TRUE;
		}
		
		if((gBMSData.Sys_Mod.sys_mode != SYS_MODE_CHARGE) && (soc_ovp_flag == FALSE))
		{
				soc_ovp_flag = TRUE;
		}

		if ((gBMSData.BattPar.VoltCellMax >=(gBMSConfig.BQ76Para.OV_Thresh-2)) &&
			(gBMSData.Sys_Mod.sys_mode == SYS_MODE_CHARGE) &&
			(soc_ovp_flag == TRUE))
		{
			soc_ovp_flag = FALSE;
			gBMSData.PackCap.pack_rem_cap = gBMSData.PackCap.pack_real_cap;
			gBMSData.BattPar.SOCSys = 1000;
			return;
		}

		if((gBMSData.BattPar.VoltCellMin <= (gBMSConfig.BQ76Para.UV_Thresh+2)) &&
			 (gBMSData.Sys_Mod.sys_mode != SYS_MODE_CHARGE) &&
			 (soc_uvp_flag == TRUE))
		{
			soc_uvp_flag = FALSE;
			gBMSData.PackCap.pack_rem_cap = 0;
			gBMSData.BattPar.SOCSys = 0;
			return;
		}
		
		curr_value = abs(gBMSData.BattPar.CurrLine);
		if (gBMSData.Sys_Mod.sys_mode == SYS_MODE_CHARGE)
		{
				if(gBMSData.PackCap.pack_real_cap >= (gBMSData.PackCap.pack_rem_cap + curr_value))
				{
						gBMSData.PackCap.pack_rem_cap += curr_value;
				}
				else 
				{
						gBMSData.PackCap.pack_rem_cap = gBMSData.PackCap.pack_real_cap;
				}
		}
		else  if (gBMSData.Sys_Mod.sys_mode == SYS_MODE_DISCHARGE)
		{
				if(gBMSData.PackCap.pack_rem_cap >= curr_value)
				{
						gBMSData.PackCap.pack_rem_cap -= curr_value;
				}
				else
				{		
						gBMSData.PackCap.pack_rem_cap = 0;
				}
		}
		else 
		{
			//if(gBMSData.PackCap.pack_rem_cap >= 1)    //静态时10MA
			//{
			// 		gBMSData.PackCap.pack_rem_cap -= 1;
			//}
			//else
			//{		
			// 		gBMSData.PackCap.pack_rem_cap = 0;
			//}
		}
		
		gBMSData.BattPar.SOCSys = gBMSData.PackCap.pack_rem_cap*1000/gBMSData.PackCap.pack_real_cap;
		if(gBMSData.BattPar.SOCSys > SOC_LIMIT_MAX)
		{
				gBMSData.BattPar.SOCSys = 1000;
		}
}
















