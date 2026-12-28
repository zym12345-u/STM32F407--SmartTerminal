/////////////////////////////////////////////////////////////////////////////////////	 
//本程序电路只提供学习，项目参考使用，未经公司允许倒卖资料，商业使用等其他任何使用
//公司已申获知识产权证书，如有侵权行为本公司必将追究责任
//BMS电池管理开发板
//日期:2019/11/20
//版本:V1.2
//上海巴亿电子科技有限公司					  
/////////////////////////////////////////////////////////////////////////////////////

#include "bq769xx.h"
#include "DataBase.h"
#include "ConfigPara.h"
#include "iic.h"
#include "timer.h"
#include "adc.h"
#include "Rs485Data.h"
#include "gpio.h"
#include<string.h>

//-------------全局变量——-------------//
RegisterGroup  Bq769xxReg;
u8  VoltCellOffSet=0;
u16 VoltCellGainMV = 0;
u32 VoltCellGainUV = 0;
u8  BQ769xx_Init_State=0;
u8  Bq769xx_Wake_EN=0;
u8  BQ769xxGatherData[40]={0};
u16 VoltageTemp[3]={0};
//------------------------------------//

//-------------局部变量——-------------//
u8 bq769xx_Wake_cont=0;
//------------------------------------//

static void pack_temp_max_min(void);
static void pack_cell_max_min(void);

void  BQ769xx_Wake(void)
{
		//--------激活-------------------//
		BQ769xx_WAKE_ON;	
		delay_ms(1000);
		BQ769xx_WAKE_OFF;
}

void  BQ769xx_Set_CellMap(void)
{

   switch(gBMSConfig.Type.CellNum_Ser)
   {
     case 5:  //5串
        gBMSData.BattPar.Cells_Map=0x001F;
        break;
     case 4:  //4串
        gBMSData.BattPar.Cells_Map=0x0017;
        break;
		 case 3:  //3串
        gBMSData.BattPar.Cells_Map=0x0013;
        break;
      default: //5串
        gBMSData.BattPar.Cells_Map=0x001F;
        break;
   }     
}

void BQ769xx_Init_Para(void)
{
      Bq769xxReg.SysCtrl1.SysCtrl1Bit.ADC_EN=ADC_ENS;    //
      Bq769xxReg.SysCtrl1.SysCtrl1Bit.TEMP_SEL=EXTE_TEMP_ON;  //
      Bq769xxReg.SysCtrl2.SysCtrl2Bit.DELAY_DIS=ALARM_DELAY_ON; //
      //Bq769xxReg.SysCtrl2.SysCtrl2Bit.CC_EN=CC_CONTINU_DIS;     
			Bq769xxReg.SysCtrl2.SysCtrl2Bit.CC_EN=CC_CONTINU_EN;     
      Bq769xxReg.SysCtrl2.SysCtrl2Bit.CHG_ON=CHG_OFF;    //
      Bq769xxReg.SysCtrl2.SysCtrl2Bit.DSG_ON=DSG_OFF;    //
	
      Bq769xxReg.Protect1.Protect1Bit.RSNS=OCD_SCD_HIGH_RANGE;  //
      Bq769xxReg.Protect1.Protect1Bit.SCD_DELAY = gBMSConfig.BQ76Para.SCD_Delay;   //
      Bq769xxReg.Protect2.Protect2Bit.OCD_DELAY = gBMSConfig.BQ76Para.OCD_Delay;   //
      Bq769xxReg.Protect1.Protect1Bit.SCD_THRESH =gBMSConfig.BQ76Para.SCD_Thresh; //
      Bq769xxReg.Protect2.Protect2Bit.OCD_THRESH = gBMSConfig.BQ76Para.OCD_Thresh; //
      Bq769xxReg.Protect3.Protect3Bit.OV_DELAY = gBMSConfig.BQ76Para.OV_Delay;     //
      Bq769xxReg.Protect3.Protect3Bit.UV_DELAY = gBMSConfig.BQ76Para.UV_Delay;     //  
}


void BQ769xx_Read_Gain(void)
{
      u8  rcd=0;
      rcd= IIC_ReadByte(BQ769xxAddr, ADCGAIN1_RegAddr, &Bq769xxReg.ADCGain1.ADCGain1Byte  );
      rcd= IIC_ReadByte(BQ769xxAddr, ADCGAIN2_RegAddr,  &Bq769xxReg.ADCGain2.ADCGain2Byte );
      rcd= IIC_ReadByte(BQ769xxAddr, ADCOFFSET_RegAddr, &Bq769xxReg.ADCOffset);
			
      VoltCellGainUV = (365 + ((Bq769xxReg.ADCGain1.ADCGain1Byte & 0x0C) << 1) + ((Bq769xxReg.ADCGain2.ADCGain2Byte & 0xE0)>> 5));
      VoltCellGainMV = (365 + ((Bq769xxReg.ADCGain1.ADCGain1Byte & 0x0C) << 1) + ((Bq769xxReg.ADCGain2.ADCGain2Byte & 0xE0)>> 5))/1000;
      VoltCellOffSet=Bq769xxReg.ADCOffset;
			
      gBMSConfig.BQ76Para.OV_Thresh=LimitMaxMin(gBMSConfig.BQ76Para.OV_Thresh,OV_THRESH_MAX,OV_THRESH_MIN);
      gBMSConfig.BQ76Para.UV_Thresh=LimitMaxMin(gBMSConfig.BQ76Para.UV_Thresh,UV_THRESH_MAX,UV_THRESH_MIN);
	  			
      Bq769xxReg.OVTrip = (u8)(((((unsigned long)(gBMSConfig.BQ76Para.OV_Thresh - Bq769xxReg.ADCOffset)*1000)/VoltCellGainUV - OV_THRESH_BASE)>>4)&0xff);   //???????4180
      Bq769xxReg.UVTrip = (u8)(((((unsigned long)(gBMSConfig.BQ76Para.UV_Thresh - Bq769xxReg.ADCOffset)*1000)/VoltCellGainUV - UV_THRESH_BASE)>>4)&0xff);   //???????  3200
      Bq769xxReg.CCCfg=0x19;

	    (void) rcd;
}

u8 BQ769xx_Write_Config(void)
{       
     u8  ret=0;
     u8  rcd=0;
     u8  Count=0;  
     u8  err=0; 
     u8  bqSysCtrProtectionConfig[11]={0};  
     do{   
         rcd=IIC_WritByteMore(BQ769xxAddr, SYS_CTRL1_RegAddr, &(Bq769xxReg.SysCtrl1.SysCtrl1Byte), 8);    //?????????
         rcd =IIC_ReadByteMore(BQ769xxAddr, SYS_CTRL1_RegAddr, bqSysCtrProtectionConfig, 8);
         // rcd=IIC_WritByteMore(BQ769xxAddr, CELLBAL1_RegAddr, &(Bq769xxReg.CellBal1.CellBal1Byte), 11);    //?????????
        //  rcd =IIC_ReadByteMore(BQ769xxAddr, CELLBAL1_RegAddr, bqSysCtrProtectionConfig, 11);
			 
         if(bqSysCtrProtectionConfig[0]!=Bq769xxReg.SysCtrl1.SysCtrl1Byte || bqSysCtrProtectionConfig[1]!=Bq769xxReg.SysCtrl2.SysCtrl2Byte 
             ||bqSysCtrProtectionConfig[2] != Bq769xxReg.Protect1.Protect1Byte||bqSysCtrProtectionConfig[3] != Bq769xxReg.Protect2.Protect2Byte
             || bqSysCtrProtectionConfig[4] != Bq769xxReg.Protect3.Protect3Byte|| bqSysCtrProtectionConfig[5] != Bq769xxReg.OVTrip
             || bqSysCtrProtectionConfig[6] != Bq769xxReg.UVTrip || bqSysCtrProtectionConfig[7] != Bq769xxReg.CCCfg )
          {
              err++;
          }
         Count++;
      }while((err!=0)&&(Count<5)); 
     
     if((err==0)||(Count<5))
     {
          ret=gRET_OK;
     }
     else
     {
          ret=gRET_NG;
          Bq769xxReg.SysCtrl1.SysCtrl1Byte=0;
          Bq769xxReg.SysCtrl2.SysCtrl2Byte=0;
          Bq769xxReg.Protect1.Protect1Byte=0;
          Bq769xxReg.Protect2.Protect2Byte=0;
          Bq769xxReg.Protect3.Protect3Byte=0;
          Bq769xxReg.OVTrip=0;
          Bq769xxReg.UVTrip=0;
          Bq769xxReg.CCCfg=0; 
     }
		 (void) rcd;
     return  ret;  
}		 


void BQ769xx_Init(void)
{     
      u8  rcd=0;
      //--------设置电池 温度分布------//
      BQ769xx_Set_CellMap();
     //---------参数初始化-------------//
      BQ769xx_Init_Para();
     //---------读取电压增益和偏置-----//
      BQ769xx_Read_Gain();
     //----------参数配置--------------//
      rcd=BQ769xx_Write_Config();
	    
      if(rcd==gRET_OK)
      {
          BQ769xx_Init_State=1;
          BQ769xx_STAT_CLEAR(0x10U);   /* 清 OVRD_ALERT 锁存位：它会让芯片禁用 CHG/DSG 驱动 */
      }
      else
      {
          BQ769xx_Init_State=0;
      }
}


u16 LimitMaxMin(u16 InValue,u16 gMax,u16 gMin)
{
		u16 valueout=0;
	
	  valueout=InValue;
    if(InValue>gMax )
    {
        valueout=gMax;
    }
 
    if(InValue<gMin )
    {
        valueout=gMin;
    }
    return valueout;
}


void BQ769xx_GetData(void) 
{   
		u8  rcd=0;
		u8  ia=0,ib=0;
		u16 cells_map=gBMSData.BattPar.Cells_Map;
		u8  VoltOffset=0;     
		u16 AdcCurr=0;

    if(TaskTimePare.Tim200ms_flag != 1)
    {
					return;
		}

		//---------------------采集BQ769xx数据-------------------------------//
		rcd= IIC_ReadByteMore(BQ769xxAddr, VC1_HI_RegAddr, BQ769xxGatherData,40);   //.VCell1.VCell1Byte.VC1_HI
		if( rcd==gRET_OK )
		{
			memcpy(&(Bq769xxReg.VCell1.VCell1Byte.VC1_HI), BQ769xxGatherData, 40);
		}
	 //--------------------------??????-----------------------------------//        
		for(ia=0;ia<SYS_CELL_MAX;ia++)
		{   
				if(cells_map&0x01)
				{
						if(Bq769xxReg.ADCOffset&0x80)
						{
								VoltOffset= 0x100-Bq769xxReg.ADCOffset;
								gBMSData.BattPar.VoltCell[ib]=(u16)(((unsigned long)((BQ769xxGatherData[ia*2]*256)+BQ769xxGatherData[ia*2+1])*VoltCellGainUV)/1000-VoltOffset);
						}
						else
						{       
								VoltOffset= Bq769xxReg.ADCOffset; 
								gBMSData.BattPar.VoltCell[ib]=(u16)(((unsigned long)((BQ769xxGatherData[ia*2]*256)+BQ769xxGatherData[ia*2+1])*VoltCellGainUV)/1000+VoltOffset);
						}
						ib++;
				}
				cells_map=cells_map>>1;
		}

		//-----------------------------?????-----------------------------------//
		gBMSData.BattPar.VoltLine=(u16)(((unsigned long)((BQ769xxGatherData[30]*256)+BQ769xxGatherData[31])*BATVOLTLSB)/1000);   //MV
		//-----------------------------????-----------------------------------//
		
		for(ia=0;ia<SYS_TEMPEXT_MAX;ia++)
		{   
				 VoltageTemp[ia]=((unsigned long)((BQ769xxGatherData[ia*2+32]*256)+BQ769xxGatherData[ia*2+32+1])*382)/1000;
				 gBMSData.BattPar.TempCell[ia]=TemChange(VoltageTemp[ia]);
		}
		 
		//-----------------------------?????---------------------------------//     
		AdcCurr=(u16)(BQ769xxGatherData[38]*256)+BQ769xxGatherData[39];

		if(AdcCurr&0x8000)
		{
				AdcCurr=0x10000-AdcCurr;
				gBMSData.BattPar.CurrLine=0x10000-(u16)(((unsigned long) AdcCurr*CRUUVOLTLSB)/gBMSConfig.Type.ShuntSpec) ;   //LBS=8.44uV , 采样电阻：5mO
		}
		else
		{
				gBMSData.BattPar.CurrLine=(u16)(((unsigned long)AdcCurr*CRUUVOLTLSB)/gBMSConfig.Type.ShuntSpec) ;   //LBS=8.44uV , 采样电阻：5mO
				
		}

		pack_temp_max_min();
		pack_cell_max_min();
		
		(void) rcd;																																					
}

void BQ769xx_GetConfig(void) 
{
		u8  rcd=0;
		u8  BQ769xxGatherConfig[12]={0};
		if(TaskTimePare.Tim500ms_flag==1 )
    {
				rcd= IIC_ReadByteMore(BQ769xxAddr, SYS_STAT_RegAddr, BQ769xxGatherConfig,12);
				if( rcd==gRET_OK )
				{
					memcpy(&(Bq769xxReg.SysStatus.StatusByte), BQ769xxGatherConfig, 12);
				}
		}
}

u8 BQ769xx_DSGSET(u8 ONOFF)
{
    u8 ret=gRET_OK; 
    u8 rcd=0;
    
    if( ONOFF>1)
    {
        return gRET_NG ;
    }
    rcd=IIC_ReadByte(BQ769xxAddr, SYS_CTRL2_RegAddr, &(Bq769xxReg.SysCtrl2.SysCtrl2Byte));
    if(rcd!=gRET_OK)
    {
        return gRET_NG;
    }
    
    if(ONOFF==1)
    {
          IIC_WritByte(BQ769xxAddr, SYS_CTRL2_RegAddr, Bq769xxReg.SysCtrl2.SysCtrl2Byte|0x02); 
    }
    else
    {
          IIC_WritByte(BQ769xxAddr, SYS_CTRL2_RegAddr, Bq769xxReg.SysCtrl2.SysCtrl2Byte&0xFD);
    }
    return ret;
}


u8 BQ769xx_CHGSET(u8 ONOFF)
{
    u8 ret=gRET_OK; 
    u8 rcd=0; 
    
    if( ONOFF>1)
    {
        return gRET_NG ;
    }
    
    rcd = IIC_ReadByte(BQ769xxAddr, SYS_CTRL2_RegAddr,  &Bq769xxReg.SysCtrl2.SysCtrl2Byte );
    
    if(rcd!=gRET_OK)
    {
        return gRET_NG ;
    }
    
    if(ONOFF==1)
    {
          IIC_WritByte(BQ769xxAddr, SYS_CTRL2_RegAddr, Bq769xxReg.SysCtrl2.SysCtrl2Byte|0x01 ); 
     }
     else
     {
          IIC_WritByte(BQ769xxAddr, SYS_CTRL2_RegAddr, Bq769xxReg.SysCtrl2.SysCtrl2Byte&0xFE );
     }
    return ret ;
}


u8 BQ769xx_STATE_GET(void)
{
  u8 rcd=0;
  u8 BQ_Stat=0;
  
  rcd=IIC_ReadByte(BQ769xxAddr, SYS_STAT_RegAddr, &BQ_Stat  );
  (void) rcd;
  return  BQ_Stat;
}


u8 BQ769xx_STAT_CLEAR(u8 statvalue)
{
  u8 ret=gRET_OK;
  u8 BQ_Stat=0;
  u8 rcd=0;
  
  rcd=IIC_WritByte(BQ769xxAddr, SYS_STAT_RegAddr,statvalue);
	
  rcd=IIC_ReadByte(BQ769xxAddr, SYS_STAT_RegAddr, &BQ_Stat );
		
  if((BQ_Stat&statvalue)==0)
  {
      ret=gRET_OK;
  }
  else
  {
     ret=gRET_NG;
  }
  
  (void)  rcd;
  return  ret;
}


u8 Enter_Ship_Mode(void)
{

    u8 ret=gRET_OK; 
    u8 rcd=0; 

    rcd = IIC_ReadByte(BQ769xxAddr, SYS_CTRL1_RegAddr,  &Bq769xxReg.SysCtrl1.SysCtrl1Byte );
    
    if(rcd!=gRET_OK)
    {
        return gRET_NG;
    }
    
    Bq769xxReg.SysCtrl1.SysCtrl1Byte|=0x01;
    Bq769xxReg.SysCtrl1.SysCtrl1Byte&=~0x02;
    IIC_WritByte(BQ769xxAddr, SYS_CTRL1_RegAddr, Bq769xxReg.SysCtrl1.SysCtrl1Byte ); 

    Bq769xxReg.SysCtrl1.SysCtrl1Byte&=~0x01;
    Bq769xxReg.SysCtrl1.SysCtrl1Byte|=0x02;
    IIC_WritByte(BQ769xxAddr, SYS_CTRL1_RegAddr, Bq769xxReg.SysCtrl1.SysCtrl1Byte); 

    return  ret;
}

u8 BQ769xx_CC_ONESHOT_SET(u8 ONOFF)
{
    u8 ret=gRET_OK; 
    u8 rcd=0;
    
    if( ONOFF>1)
    {
        return gRET_NG ;
    }
    rcd=IIC_ReadByte(BQ769xxAddr, SYS_CTRL2_RegAddr, &(Bq769xxReg.SysCtrl2.SysCtrl2Byte));
    if(rcd!=gRET_OK)
    {
        return gRET_NG;
    }
    
    if(ONOFF==1)
    {
          IIC_WritByte(BQ769xxAddr, SYS_CTRL2_RegAddr, Bq769xxReg.SysCtrl2.SysCtrl2Byte|0x20); 
    }
    else
    {
          IIC_WritByte(BQ769xxAddr, SYS_CTRL2_RegAddr, Bq769xxReg.SysCtrl2.SysCtrl2Byte&0xDF);
    }
		rcd=IIC_ReadByte(BQ769xxAddr, SYS_CTRL2_RegAddr, &(Bq769xxReg.SysCtrl2.SysCtrl2Byte));
    return ret;
}

u8 balance_write_regs(u8 cellbalanbyte1,u8 cellbalanbyte2,u8 cellbalanbyte3 )
{
    u8 ret=gRET_OK; 
    u8 rcd=0; 
    u8 write_regs[3]={0};
    u8 read_regs[3]={0};
    u8 ia=0;  
    u16 cells_map=gBMSData.BattPar.Cells_Map;

    write_regs[0]=cellbalanbyte1;
    write_regs[1]=cellbalanbyte2;
    write_regs[2]=cellbalanbyte3;
    
    rcd=IIC_WritByteMore(BQ769xxAddr, CELLBAL1_RegAddr, write_regs,3);
    
    if( rcd!=gRET_OK )
    {
          return  gRET_NG;
    }
    
    rcd=IIC_ReadByteMore(BQ769xxAddr, CELLBAL1_RegAddr, read_regs,3);
    if( rcd!=gRET_OK )
    {
          return  gRET_NG;
    }
    
    for(ia=0; ia<3; ia++ )
    {
        if(read_regs[ia]!=write_regs[ia])
        {
            ret=gRET_NG;
        }
    }
		(void) cells_map;
    return ret;
}

void cell_balan_locatget(u32 balaCellSw, u16* cellbalaset)
{
		u8 ia=0;
    u8 ib=0;
    u8 cntset=0;
    u16 cells_map=0;
    u32 outcellsw=0;
		
		
		for(ia=0; ia<gBMSConfig.Type.CellNum_Ser; ia++)
		{
				cntset=0;
				cells_map=gBMSData.BattPar.Cells_Map;
				for(ib=0; ib<SYS_CELL_MAX;ib++)
				{	
						if(cells_map&0x01)
						{
								if(cntset == ia)
								{
										cntset++;
										if(balaCellSw&(0x0001<<ia))
										{
												outcellsw |= 0x0001<<ib;
												break;
										}
								}
								else
								{
										cntset++;
								}
						 }
						 cells_map=cells_map>>1;
				}	
		}
    *cellbalaset=outcellsw;
    (void)cells_map;
}

u8 Balan_Pack_Check(void)
{   
    u8 ret=gRET_OK;
    u8 ia=0;
	  u8 ib=0;
		u16 volta_temp;
		u8 volta_flag;

	  static u8 stup_balan=0;
		static u16 volta_cell_sort[PACK_CELL_MAX] = {0}; 
		static u8 volta_flag_sort[PACK_CELL_MAX] = {0};
		static u16 balanwait_cnt=0;
	  static u16 balantime_cnt=0;
		
		
    if(TaskTimePare.Tim200ms_flag==0)
    {
      return gRET_TM;
    }
     
	  if(gBMSData.BalaPar.Bala_force_on == 1)
		{
				return gRET_NG;
		}
		
    switch(stup_balan)
    {   
			case PCB_SEQ_INIT:
				gBMSData.BalaPar.bala_state = 0;
				gBMSData.BalaPar.bala_ctrl_sw = 0;
				gBMSData.BalaPar.bala_dischg=0;
			
				Bq769xxReg.CellBal1.CellBal1Byte=0;
				Bq769xxReg.CellBal2.CellBal2Byte=0;
				Bq769xxReg.CellBal3.CellBal3Byte=0;
				balance_write_regs(Bq769xxReg.CellBal1.CellBal1Byte, Bq769xxReg.CellBal2.CellBal2Byte, Bq769xxReg.CellBal3.CellBal3Byte ); 
				stup_balan = PCB_SEQ_WAIT;
				break;		
			case PCB_SEQ_WAIT:
				if(++balanwait_cnt > 10)
				{
						balanwait_cnt = 0;
						stup_balan = PCB_SEQ_CHK;
				}
				break;
			case PCB_SEQ_CHK:
				if(gBMSData.Sys_Mod.sys_mode != SYS_MODE_STANDBY)
				{
						stup_balan = PCB_SEQ_INIT;
						break;
				}
				if(((gBMSData.BattPar.VoltCellMax - gBMSData.BattPar.VoltCellMin) < gBMSConfig.Balan.balanc_diffe_volt)||(gBMSData.BattPar.VoltCellMin < gBMSConfig.Balan.balanc_start_volt))
				{
						stup_balan = PCB_SEQ_INIT;
						break;
				}
				stup_balan = PCB_SEQ_SELECT;
				break;
			case PCB_SEQ_SELECT:

			    for(ia=0;ia<gBMSConfig.Type.CellNum_Ser; ia++)  
					{
							volta_cell_sort[ia] = gBMSData.BattPar.VoltCell[ia];
							volta_flag_sort[ia] = ia; 
					}
          for(ia=0;ia<gBMSConfig.Type.CellNum_Ser; ia++)   
				  {
							for(ib=0;ib<(gBMSConfig.Type.CellNum_Ser -1); ib++)   
							{
									if(volta_cell_sort[ib] < volta_cell_sort[ib+1])
									{
											volta_temp = volta_cell_sort[ib+1];
											volta_cell_sort[ib+1] = volta_cell_sort[ib];
											volta_cell_sort[ib] = volta_temp;
										
											volta_flag = volta_flag_sort[ib+1];
											volta_flag_sort[ib+1] = volta_flag_sort[ib];
											volta_flag_sort[ib] = volta_flag;
									}
							}
					}
					for(ia = 0; ia < gBMSConfig.Balan.balanc_number_max; ia++)
					{
							gBMSData.BalaPar.bala_ctrl_sw |= (0x00000001 << volta_flag_sort[ia]);
					}
					stup_balan = PCB_SEQ_MAP;
          break;
        case PCB_SEQ_MAP:  
					cell_balan_locatget(gBMSData.BalaPar.bala_ctrl_sw, &gBMSData.BalaPar.bala_dischg);
					stup_balan = PCB_SEQ_SET;
          break;
        case PCB_SEQ_SET:
 
					Bq769xxReg.CellBal1.CellBal1Byte=gBMSData.BalaPar.bala_dischg&0x1F;
					Bq769xxReg.CellBal2.CellBal2Byte=(gBMSData.BalaPar.bala_dischg>>5)&0x1F;
					Bq769xxReg.CellBal3.CellBal3Byte=(gBMSData.BalaPar.bala_dischg>>10)&0x1F;
					balance_write_regs( Bq769xxReg.CellBal1.CellBal1Byte, Bq769xxReg.CellBal2.CellBal2Byte, Bq769xxReg.CellBal3.CellBal3Byte ); 
				  gBMSData.BalaPar.bala_state = 1;
					stup_balan=PCB_SEQ_BALA_TIM;
          break;
        case PCB_SEQ_BALA_TIM:
					if(++balantime_cnt>900)  
          {
							stup_balan = PCB_SEQ_INIT;
              balantime_cnt=0;
							gBMSData.BalaPar.bala_state = 0;
							gBMSData.BalaPar.bala_ctrl_sw = 0;
							gBMSData.BalaPar.bala_dischg=0;
						
							Bq769xxReg.CellBal1.CellBal1Byte=0;
							Bq769xxReg.CellBal2.CellBal2Byte=0;
							Bq769xxReg.CellBal3.CellBal3Byte=0;
							balance_write_regs( Bq769xxReg.CellBal1.CellBal1Byte, Bq769xxReg.CellBal2.CellBal2Byte, Bq769xxReg.CellBal3.CellBal3Byte ); 
          }
          break;
        default:
          break;  
     }
     return ret;
}


static void pack_temp_max_min(void)
{
		 u8 ia;
	   u16 temp_max;
		 u16 temp_min;
			
		 temp_max = gBMSData.BattPar.TempCell[0];
		 temp_min = gBMSData.BattPar.TempCell[0];
		 for(ia=1;ia<gBMSConfig.Type.TempNum;ia++)
		 {
					if(temp_max < gBMSData.BattPar.TempCell[ia])
					{
							temp_max = gBMSData.BattPar.TempCell[ia];
					}
					if(temp_min > gBMSData.BattPar.TempCell[ia])
					{
							temp_min = gBMSData.BattPar.TempCell[ia];
					}
		 }
		 gBMSData.BattPar.TempPackMax = temp_max;
		 gBMSData.BattPar.TempPackMin = temp_min;
}

static void pack_cell_max_min(void)
{
		 u8 ia;
		 u16 volt_max;
		 u16 volt_min;
	
		 volt_max = gBMSData.BattPar.VoltCell[0];
		 volt_min = gBMSData.BattPar.VoltCell[0];
	
		 for(ia = 1;ia < gBMSConfig.Type.CellNum_Ser;ia++)
		 {
				if(volt_max<gBMSData.BattPar.VoltCell[ia])
				{
						volt_max=gBMSData.BattPar.VoltCell[ia];
				}
				if(volt_min > gBMSData.BattPar.VoltCell[ia])
				{
						volt_min = gBMSData.BattPar.VoltCell[ia];
				}
		 }
		 gBMSData.BattPar.VoltCellMax = volt_max;
		 gBMSData.BattPar.VoltCellMin = volt_min;
}


void  BQ769xx_Oper_Comm(void)
{
    if((TaskTimePare.Tim100ms_flag==1)||(Bq769xx_Oper_EN==OPER_ON ) )
    {   
				switch (Bq769xx_Oper_Type)
				{
				case COMM_DSG_ON:
				  BQ769xx_DSGSET(OPER_ON);
					Bq769xx_Oper_EN=OPER_OFF;
					Bq769xx_Oper_Type=0;
					break;
				case COMM_DSG_OFF:
					BQ769xx_DSGSET(OPER_OFF);
					Bq769xx_Oper_EN=OPER_OFF;
					Bq769xx_Oper_Type=0;
					break;
				case COMM_CHG_ON:
					BQ769xx_CHGSET(OPER_ON);
					Bq769xx_Oper_EN=OPER_OFF;
					Bq769xx_Oper_Type=0;
					break;
				case COMM_CHG_OFF:
					BQ769xx_CHGSET(OPER_OFF);
					Bq769xx_Oper_EN=OPER_OFF;
					Bq769xx_Oper_Type=0;
					break;	
				case COMM_CLEAR_ALERT:
					
					break;
				case COMM_ENTER_SHIP:
						Power_Down();
					break;
				default: break;
				}
		}
}

void Power_Down(void)
{
		Enter_Ship_Mode();
		Bq769xx_Oper_EN=OPER_OFF;
		Bq769xx_Oper_Type=0;
		SYS_POWER_OFF;
}

void  BQ769xx_Wake_Comm(void)
{
	if((TaskTimePare.Tim500ms_flag==1)&&(Bq769xx_Wake_EN==1))
	{
			if(bq769xx_Wake_cont&0x80)
			{
					if((bq769xx_Wake_cont&0x7f)>=WAKE_TIME_OUT_1S)
					{
							BQ769xx_WAKE_OFF;
							bq769xx_Wake_cont=0;
							Bq769xx_Wake_EN=0;
							BQ769xx_Init();
					}
					else  
					{
							bq769xx_Wake_cont++;
					}
			}
			else 
			{		
					BQ769xx_WAKE_ON;
					bq769xx_Wake_cont=0;
					bq769xx_Wake_cont|=0x80;
			}
	}
}






































