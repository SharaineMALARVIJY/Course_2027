/*
 *  lib_ENS_II1_lcd.h
 *
 *  Created on: 18 dec. 2024
 *  Modified on jan 2025
 *      Author: dufresne
 */

#ifndef LIB_HERKULEX_H_
#define LIB_HERKULEX_H_


void miseRnFormeHerkuleX(uint8_t *message,uint8_t *data,uint8_t ID,uint8_t cmd);
void writeMessageHerkuleX(uint8_t *donnees);
void resetHerkuleX(uint8_t ID);
void lectureRAMHerkuleX(uint8_t* buffer, uint8_t ID,uint8_t adresseDepart,uint8_t lengthData);
void ecritureRAMHerkuleX(uint8_t ID, uint8_t adresse_depart,uint8_t *data,uint8_t nb_data);
void lectureEEPHerkuleX(uint8_t adresse_depart,uint8_t adresse_fin,uint8_t ID);
void ecritureEEPHerkuleX(uint8_t adresse_depart,uint8_t *data,uint8_t ID);
void controlPositionIJOGHerkuleX(uint8_t ID, int angle, uint8_t temps_depart);
void controlPositionIJOGHerkuleXInterpole(uint8_t ID, int angle1, int angle2,
                                         uint8_t dixiemes, uint8_t temps_depart);
void controlPositionSJOGHerkuleX(uint8_t ID,uint16_t position,uint8_t temps_depart);
void rollbackHerkuleX();
uint16_t lectureStatusHerkuleX(uint8_t ID);
void changementIDHerkuleX(uint8_t oldID,uint8_t newID);
#endif /* LIB_ENS_II1_LCD_H_ */
