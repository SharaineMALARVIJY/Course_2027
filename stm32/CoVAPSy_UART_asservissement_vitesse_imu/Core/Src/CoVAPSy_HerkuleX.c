/*
 * lib_ENS_II1_lcd.c
 *
 *  Created on: 18 dec. 2024
 *  Modified on jan 2025
 *      Author: dufresne
 */

#include "tim.h"
#include "usart.h"
#include <stdio.h>

#define EEP_WRITE		0x01
#define EEP_READ		0x02
#define RAM_WRITE		0x03
#define RAM_READ		0x04
#define I_JOG			0x05
#define S_JOG			0x06
#define RQTSTAT			0x07
#define CMD_ROLLBACK	0x08
#define CMD_RESET		0x09

//premier bit de STAT pour analyser une erreur
#define STAT_voltage 	 	0x01
#define STAT_POT 		 	0x02
#define STAT_temperature 	0x04
#define STAT_packet		 	0x08
#define STAT_overload 	 	0x10
#define STAT_driver_fault 	0x20
#define STAT_EEP_distorded 	0x40

//deuxième bit de STAT pour analyser une erreur
#define STAT_moving_flag 	  0x01
#define STAT_inposition_flag  0x02
#define STAT_checksum_error   0x04
#define STAT_unknown_command  0x08
#define STAT_exceed_range 	  0x10
#define STAT_garbage 		  0x20
#define STAT_motor_on 		  0x40


void miseEnFormeHerkuleX(uint8_t *message,uint8_t ID, uint8_t cmd, uint8_t *data, uint8_t lengthData){
	if(lengthData > 50) return;
	int i=0;
	uint8_t size,checksum1,checksum2;
	//Calcul de size
	size = 7+lengthData;

	//Calcul de checksum1
	checksum1=size^ID^cmd;
	while(i<lengthData){
		checksum1=checksum1^data[i];
		i++;
	}
	checksum1=checksum1 & 0xFE;

	//Calcul de checksum2
	checksum2=(~checksum1)&0xFE;

	//creation du message avec commandes, checksum et data
	message[0]=0xFF;
	message[1]=0xFF;
	message[2]=size;
	message[3]=ID;
	message[4]=cmd;
	message[5]=checksum1;
	message[6]=checksum2;
	i=0;
	while(i<lengthData){
		message[i+7]=data[i];
		i++;
	}

	return ;
}

void writeMessageHerkuleX(uint8_t *message){
	int length = message[2];
	HAL_UART_Transmit(&huart1, (uint8_t *)message, length ,500);
}

void resetHerkuleX(uint8_t ID){
	uint8_t message_reset[7], size = 7, checksum1, checksum2;
	checksum1=size^ID^CMD_RESET;
	checksum1=checksum1 & 0xFE;
	checksum2=(~checksum1)&0xFE;
	message_reset[0]=0xFF;
	message_reset[1]=0xFF;
	message_reset[2]=size;
	message_reset[3]=ID;
	message_reset[4]=CMD_RESET;
	message_reset[5]=checksum1;
	message_reset[6]=checksum2;
	writeMessageHerkuleX(message_reset);
	return;
}

void lectureRAMHerkuleX(uint8_t* buffer, uint8_t ID,uint8_t adresseDepart,uint8_t lengthData){
	uint8_t data[3];
	uint8_t message[20];
	if(lengthData > 50) return;
	data[0]=0x35;//adresseDepart;
	data[1]=lengthData;
	miseEnFormeHerkuleX(message,ID,RAM_READ,data,2);
	writeMessageHerkuleX(message);
	HAL_UART_Receive(&huart1, buffer, 7+lengthData, 100) ;
	return;
}

void ecritureRAMHerkuleX(uint8_t ID, uint8_t adresse_depart,uint8_t *data,uint8_t lengthData){
	if(lengthData > 50) return;
	uint8_t data_bis[51];
	int i=0;
	uint8_t message[60];
	data_bis[0]=adresse_depart;
	data_bis[1]=lengthData;
	for(i=0;i<lengthData;i++){
		data_bis[i+2]=data[i];
	}
	miseEnFormeHerkuleX(message,ID,RAM_WRITE,data_bis,lengthData+2);
	writeMessageHerkuleX(message);
	return;
}

//void lectureEEPHerkuleX(uint8_t ID, uint8_t adresse_depart,uint8_t lengthData){
//	if(lengthData > 50) return;
//	uint8_t data[3];
//	uint8_t message[233];
//	int i;
//	data[0]=adresse_depart;
//	data[1]=lengthData+1;
//	miseEnFormeHerkuleX(message,ID,EEP_READ,data,lengthData+1);
//	writeMessageHerkuleX(message);
//  Manque la lecture !!!
//	return;
//}

// Attention, il faut faire un reboot ensuite
void ecritureEEPHerkuleX(uint8_t ID, uint8_t adresseDepart,uint8_t *data,uint8_t lengthData){
	if(lengthData > 50) return;
	uint8_t data_bis[52];
	int i;
	uint8_t message[60];
	data_bis[0]=adresseDepart;
	data_bis[1]=lengthData;
	for(i=0;i<lengthData;i++){
		data_bis[i+2]=data[i];
	}
	miseEnFormeHerkuleX(message,ID,EEP_WRITE,data_bis,lengthData+2);
	writeMessageHerkuleX(message);
	return;
}

void changementIDHerkuleX(uint8_t oldID,uint8_t newID)
{
	uint8_t data[1];
	data[0] = newID;
	ecritureEEPHerkuleX(oldID,6,data,1);
}

static uint16_t position_depuis_angle(int angle)
{
	// Conversion historique en crans, y compris l'arrondi au cran inférieur.
	return (uint16_t)((angle + 166.4) * 3.076923);
}

void controlPositionIJOGHerkuleXInterpole(uint8_t ID, int angle1, int angle2,
                                         uint8_t dixiemes, uint8_t temps_depart)
{
	uint8_t data[6], dataLedRouge[1], message[20];
	uint16_t position = position_depuis_angle(angle1);
	if (dixiemes != 0) {
		uint16_t voisin = position_depuis_angle(angle2);
		position = (position * (10 - dixiemes) + voisin * dixiemes + 5) / 10;
	}
	dataLedRouge[0]=4;
	if((position<=0x03EB)&(position>=0x0015)){
		data[0]=position&(0x00FF);
		data[1]=(uint8_t)((position&(0xFF00))>>(8));
		data[2]=0x04;
		data[3]=ID;
		data[4]=temps_depart;
		miseEnFormeHerkuleX(message,ID,I_JOG,data,5);
		writeMessageHerkuleX(message);
	}if(position>0x03EB){
		ecritureRAMHerkuleX(ID,53,dataLedRouge,1);
	}if(position<0x0015){
		ecritureRAMHerkuleX(ID,53,dataLedRouge,1);
	}
	return;
}

void controlPositionIJOGHerkuleX(uint8_t ID, int angle, uint8_t temps_depart)
{
	controlPositionIJOGHerkuleXInterpole(ID, angle, angle, 0, temps_depart);
}

// Utile ????
//void controlPositionSJOGHerkuleX(uint8_t ID,uint16_t position,uint8_t temps_depart){
//	uint8_t data[6];
//	uint8_t message[233];
//	data[0]=5;
//	data[1]=temps_depart;
//	data[2]=position&(0x00FF);
//	data[3]=(uint8_t)((position&(0xFF00))>>(8));
//	data[4]=0x04;
//	data[5]=ID;
//	miseEnFormeHerkuleX(message,ID,S_JOG,data,6);
//	writeMessageHerkuleX(message);
//	return;
//}

//RAZ to factory settings
void rollbackHerkuleX(uint8_t ID){
	uint8_t message[10], data[3];
	data[0]=1;
	data[1]=1;
	miseEnFormeHerkuleX(message,ID,CMD_ROLLBACK,data,2);
	writeMessageHerkuleX(message);
	return;
}

uint16_t lectureStatusHerkuleX(uint8_t ID){
	uint8_t message[10];
	uint16_t status;
	miseEnFormeHerkuleX(message,ID,RQTSTAT,(uint8_t*)NULL,0);
	writeMessageHerkuleX(message);
	HAL_UART_Receive(&huart1, message, 9, 100) ;
	status = (message[7]<<8)+message[8];

	return status;
}
