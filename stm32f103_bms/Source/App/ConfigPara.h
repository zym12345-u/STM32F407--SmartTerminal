/////////////////////////////////////////////////////////////////////////////////////	 
//±¾³ÌÐòµçÂ·Ö»Ìá¹©Ñ§Ï°£¬ÏîÄ¿²Î¿¼Ê¹ÓÃ£¬Î´¾­¹«Ë¾ÔÊÐíµ¹Âô×ÊÁÏ£¬ÉÌÒµÊ¹ÓÃµÈÆäËûÈÎºÎÊ¹ÓÃ
//¹«Ë¾ÒÑÉê»ñÖªÊ¶²úÈ¨Ö¤Êé£¬ÈçÓÐÇÖÈ¨ÐÐÎª±¾¹«Ë¾±Ø½«×·¾¿ÔðÈÎ
//BMSµç³Ø¹ÜÀí¿ª·¢°å
//ÈÕÆÚ:2019/11/20
//°æ±¾:V1.2
//ÉÏº£°ÍÒÚµç×Ó¿Æ¼¼ÓÐÏÞ¹«Ë¾					  
/////////////////////////////////////////////////////////////////////////////////////

#ifndef __CONFIGPARA_H
#define __CONFIGPARA_H	 
#include "sys.h"

#define EP_HEADER_ADDR   0x4000  

/*
gBMSConfig.BQ76Para.SCD_Delay=0;
                    SET: 0x00—>70us
                    SET: 0x01—>100us
                    SET: 0x02—>200us
                    SET: 0x03—>200us
gBMSConfig.BQ76Para.SCD_Thresh=0;
                            RSNS=1                RSNS=0
                    SET: 0x00—>44mv         0x00—>22mv
                    SET: 0x01—>67mv         0x01—>33mv
                    SET: 0x02—>89mv         0x02—>44mv
                    SET: 0x03—>111mv        0x03—>56mv
                    SET: 0x04—>133mv        0x04—>67mv
                    SET: 0x05—>155mv        0x05—>78mv
                    SET: 0x06—>178mv        0x06—>89mv
                    SET: 0x07—>200mv        0x07—>100mv

gBMSConfig.BQ76Para.OCD_Delay=0;
                    SET: 0x00—>8ms
                    SET: 0x01—>20ms
                    SET: 0x02—>40ms
                    SET: 0x03—>80ms
                    SET: 0x04—>160ms
                    SET: 0x05—>320ms
                    SET: 0x06—>640ms
                    SET: 0x07—>1280ms
gBMSConfig.BQ76Para.OCD_Thresh=0;
                            RSNS=1            RSNS=0
                    SET: 0x00—>17mv        0x00—>8mv
                    SET: 0x01—>22mv        0x01—>11mv
                    SET: 0x02—>28mv        0x02—>14mv
                    SET: 0x03—>33mv        0x03—>17mv
                    SET: 0x04—>39mv        0x04—>19mv
                    SET: 0x05—>44mv        0x05—>22mv
                    SET: 0x06—>50mv        0x06—>25mv
                    SET: 0x07—>56mv        0x07—>28mv
                    SET: 0x08—>61mv        0x00—>31mv
                    SET: 0x09—>67mv        0x01—>33mv
                    SET: 0x0A—>72mv        0x02—>36mv
                    SET: 0x0B—>78mv        0x03—>39mv
                    SET: 0x0C—>83mv        0x04—>42mv
                    SET: 0x0D—>89mv        0x05—>44mv
                    SET: 0x0E—>94mv        0x06—>47mv
                    SET: 0x0F—>100mv       0x07—>50mv

gBMSConfig.BQ76Para.UV_Delay=0;
                    SET: 0x00—>1s
                    SET: 0x01—>4s
                    SET: 0x02—>8s
                    SET: 0x03—>16s
gBMSConfig.BQ76Para.OV_Delay=0;
                    SET: 0x00—>1s
                    SET: 0x01—>4s
                    SET: 0x02—>8s
                    SET: 0x03—>16s

gBMSConfig.BQ76Para.UV_Thresh=1580;     
                    ??: MV
gBMSConfig.BQ76Para.OV_Thresh=4180;
                    ??: MV
*/


 typedef struct System_Type
 {
		u64 CapaRate;      //µç³Ø°ü×ÜÈÝÁ¿  
		u8 VoltSpec;       // µç³Ø°ü×ÜÑ¹¹æ¸ñ
		u8 CellNum_Ser;    //µç³Ø°ü´®Êý
	 	u8 CellNum_Par;    //µç³Ø°ü²¢Êý
		u8 TempNum;        //µç³Ø°üÎÂ¶ÈÊýÁ¿
		u16 ShuntSpec;     //µç³Ø°ü·ÖÁ÷Æ÷¹æ¸ñ
		u16 OCVDaleyTime;   //¾²Ö¹Ö®ºó S/ÃëºóOCVÐ£×¼ 
  }sSystem_Type;

typedef struct System_Balan
{ 
	u16 balanc_start_volt;
	u16 balanc_diffe_volt;
	u16 balanc_number_max;   
	u16 balanc_oneall_time;	
}sSystem_Balan;

 typedef struct System_Alar_BQ76Para{
  u8 SCD_Delay;      //·Åµç¶ÌÂ·ÑÓÊ±Ê±¼ä
  u8 SCD_Thresh;     //·Åµç¶ÌÂ·ãÐÖµ
  u8 OCD_Delay;      //·Åµç¹ýÁ÷ÑÓÊ±
  u8 OCD_Thresh;     //·Åµç¹ýÁ÷ãÐÖµ
  u8 UV_Delay;       //µ¥ÌåÇ·Ñ¹ÑÓÊ±
  u8 OV_Delay;       //µ¥Ìå¹ýÑ¹ÑÓÊ±
  u16 UV_Thresh;     //µ¥ÌåÇ·Ñ¹ãÐÖµ
  u16 OV_Thresh;     //µ¥Ìå¹ýÑ¹ãÐÖµ     
 }sSystem_BQ76Para;


 typedef struct BMSConfig{
   
   u8 DataLeng;
   sSystem_Type        Type;      
   sSystem_Balan       Balan ; 
   sSystem_BQ76Para    BQ76Para;
   u8  DataCRC;
  }sBMSConfig;

extern  sBMSConfig   gBMSConfig;


	
	
void InitPara0(void);
void WriteAllData(void);
void System_Pare_Get(void);


	
	
#endif




