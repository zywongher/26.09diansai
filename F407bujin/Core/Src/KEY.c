#include "KEY.h"

uint16_t Key_Num;

uint16_t Key_GetNum(void)
{
	uint16_t Temp ;
	if(Key_Num)
	{
		Temp = Key_Num ;
		Key_Num = 0;
		return Temp ;
	}

}

uint8_t Key_GetState(void)
{
	if(HAL_GPIO_ReadPin (KEY1_GPIO_Port,KEY1_Pin) == 0)
	{
		return 1;
	}
	if(HAL_GPIO_ReadPin (KEY2_GPIO_Port,KEY2_Pin) == 0)
	{
		return 2;
	}
	
	return 0;//没被按下
}


//按键定时器中断函数
void Key_Tick(void)
{
	static uint16_t Count;//静态变量默认值为零，函数退出后值不会消失
	static uint8_t  CurrState , Prevstate;
	
	Count ++;
	if(Count >=20)
	{
		Count =0;
		Prevstate = CurrState;
		CurrState = Key_GetState();
	}
	
	if(CurrState == 0&& Prevstate != 0)//检测松手瞬间
	{
		Key_Num =Prevstate;
	}
	
}