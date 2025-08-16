#ifndef _CMSIS_I2C_H_
#define _CMSIS_I2C_H_

//Includes
///////////////////////////////////////////////////////
#include "stm32f1xx.h"
#include "stdbool.h"
///////////////////////////////////////////////////////


//I2C debug
///////////////////////////////////////////////////////
#define I2C_TIMEOUT_CNT_BREAK 100000UL
///////////////////////////////////////////////////////
uint8_t cmsis_i2c_error_mask;///<returns I2C conversion errors:busy,start,addr,NACK...
/* ERROR MASK 
0x01-BUSY flag
0x02-start error
0x04-no end of address transmission or address NACK
0x08-data register isnt empty before transmission
0x10-no ACK after byte transmission
0x20-not last byte reception error
0x40-last byte reception error
*/
///////////////////////////////////////////////////////


////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
///@brief I2C address transmission blocking function
///@param addrWR-->address of slave << 1 | read or write
///@return 1-ACK from slave, 0 - silence
bool CMSIS_I2C_MasterAddrPoll(uint8_t addrWR){
	
	if(READ_BIT(I2C1->CR2,I2C_SR2_BUSY)) { //if line is busy
		CLEAR_BIT(I2C1->CR1,I2C_CR1_PE); //turn off peripheral
		SET_BIT(I2C1->CR1,I2C_CR1_PE);	//turn on peripheral
		cmsis_i2c_error_mask|=0x01;
		return 0; //BUSY error
	}
	
	uint32_t i2c_timeout_counter=0;	//timeout counter, for em exit from while() in case of errors
	
	CLEAR_BIT(I2C1->CR1,I2C_CR1_POS);	//clear the POS bit beacouse the datasheet says so
	
//START///////////////////////////////////
	SET_BIT(I2C1->CR1, I2C_CR1_START); //start procedure
	while((READ_BIT(I2C1->SR1,I2C_SR1_SB))==0){	//wait stop of start procedure
		if(i2c_timeout_counter++>=I2C_TIMEOUT_CNT_BREAK) {	//increase timeout counter untill threshold, then em exit
			SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//emergency stop I2C transmission
			cmsis_i2c_error_mask|=0x02;
			return 0;	//start error
		}
	};
	i2c_timeout_counter=0;
	I2C1->SR1; //read this register and write address in DR to clear SB flag
//SLAVE ADDRESS///////////////////////////
	I2C1->DR = addrWR;	//i2c address + write (0) or read (1)
	while(READ_BIT(I2C1->SR1,I2C_SR1_ADDR)==0){	//the end of transmission and NACK flag at same time
		if(i2c_timeout_counter++>=I2C_TIMEOUT_CNT_BREAK) {	//increase timeout counter untill threshold, then em exit
			SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//emergency stop I2C transmission
			CLEAR_BIT(I2C1->SR1,I2C_SR1_AF); //clear NACK flag
			cmsis_i2c_error_mask|=0x04;	//no end of address transmission or NACK
			return 0;
		}
	};
	I2C1->SR1; //clear ADDR bit
	I2C1->SR2; //clear ADDR bit
	return 1;
}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
///@brief I2C byte array transmission blocking function
///@param data_ptr-->pointer for data array
///@parap size-->quantity of bytes
void CMSIS_I2C_MasterTransmit(uint8_t* data_ptr,uint8_t size){
	uint32_t i2c_timeout_counter=0;	//timeout counter, for em exit from while() in case of errors
	
	while((READ_BIT(I2C1->SR1,I2C_SR1_TXE))==0){	//wair for the TXE flag (the data register is empty)
		if(i2c_timeout_counter++>=I2C_TIMEOUT_CNT_BREAK) {	//increase timeout counter untill threshold, then em exit
			SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//emergency stop I2C transmission
			cmsis_i2c_error_mask|=0x08; //not empty data register
			return;
		}
	};
//DATA////////////////////////////////////
	for(uint8_t i=0;i<size;i++){
		I2C1->DR=*(data_ptr+i);
		while((READ_BIT(I2C1->SR1,I2C_SR1_TXE))==0 ){	//wait for the end of byte shift
			if((READ_BIT(I2C1->SR1,I2C_SR1_AF))==1 || i2c_timeout_counter++>=I2C_TIMEOUT_CNT_BREAK){	//ACK failure from slave
				SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//emergency stop I2C transmission
				cmsis_i2c_error_mask|=0x10;
				return; //no ACK from slave
			}
		}
	}
	SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//generate stop condition
	return;
}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
///@brief I2C byte array reception blocking function
///@param[out] data_ptr-->pointer for data array
///@parap size-->quantity of bytes
void CMSIS_I2C_MasterReveive(uint8_t *data_ptr,uint8_t size){
	uint32_t i2c_timeout_counter=0;
	//according to the datasheet, user has to produce different functions for 1,2,>2 data reception, but it just works
	for(uint8_t i=0;i<size;i++){
		
////not last byte/////////////////
		if(i<size-1){	
			SET_BIT(I2C1->CR1,I2C_CR1_ACK); //ACK, 
			while(READ_BIT(I2C1->SR1,I2C_SR1_RXNE)==0){	//wait for byte reception
				if(i2c_timeout_counter++>=I2C_TIMEOUT_CNT_BREAK){
					cmsis_i2c_error_mask|=0x20;	//reception eeror
					SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//emergency stop I2C transmission
					return;
				}
			};
			*(data_ptr+i)=I2C1->DR;
			
////////last byte/////////////////
		} else { 
			CLEAR_BIT(I2C1->CR1,I2C_CR1_ACK);	//NACK,datasheet p761, for n>2 data transfer
			SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//STOP
			while(READ_BIT(I2C1->SR1,I2C_SR1_RXNE)==0){	//wait for byte reception
				if(i2c_timeout_counter++>=I2C_TIMEOUT_CNT_BREAK){
					cmsis_i2c_error_mask|=0x40;	//reception eeror
					SET_BIT(I2C1->CR1,I2C_CR1_STOP);	//emergency stop I2C transmission
					return;
				}
			};
			*(data_ptr+i)=I2C1->DR;
		}
	}
	
}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
///@brief I2C bus scanning fucntion \n
///Only 1 slave address might be found
///@return slave address, if it was found
uint8_t CMSIS_I2C_Scan(void) {
	for (uint8_t addr=1;addr<=127;addr++) {	//in STM32F103C8T6 something is connected to 0 address, maybe it's the general call
		if(CMSIS_I2C_MasterAddrPoll(addr)) {
			CLEAR_BIT(cmsis_i2c_error_mask,0x04); //clear wrong address error in global var
			return addr;
		}
	}
	return 0;
}	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#endif