/*
 *  lib_ENS_II1_lcd.h
 *
 *  Created on: 18 dec. 2024
 *  Modified on jan 2025
 *      Author: dufresne
 */

#ifndef LIB_AX12_H_
#define LIB_AX12_H_


int AX12_SetGoal(int degrees);
int AX12_write(int ID, int start, int bytes, char* data);

#endif /* LIB_ENS_II1_LCD_H_ */
