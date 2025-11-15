#include "ComponenteNRF24L01.h"
#include "mbed.h"

static char bufferMOSI[33];
static char bufferMISO[33];

//-------------------------------------------------------------------
//              Lectura y Escritura de Registros
//-------------------------------------------------------------------

void SensorNRF24L01 :: escribirRegistro(char reg, char * datos, char longitud_w){
    bufferMOSI[0] = 0x20 | reg;
    for(char i = 0; i < longitud_w; i++){
        bufferMOSI[i+1] = *datos;
        datos ++;
    }
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, longitud_w + 1, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: leerRegistro(char reg, char longitud_r){
    bufferMOSI[0] = reg;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, longitud_r + 1);
    csn.write(1);
}

//-------------------------------------------------------------------
//              Comandos
//-------------------------------------------------------------------

void SensorNRF24L01 :: r_rx_payload(char * dataReceive, char longitud){
    bufferMOSI[0] = 0x61;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, longitud + 1);
    csn.write(1);
    for(char i = 0; i < longitud; i++){
        *dataReceive = bufferMISO[i+1];
        dataReceive ++;
    }
}

void SensorNRF24L01 :: w_tx_payload(char * dataTransmit, char longitud){
    bufferMOSI[0] = 0xA0;
    for(char i = 0; i < longitud; i++){
        bufferMOSI[i+1] = dataTransmit[i];
    }
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, longitud + 1, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: flush_tx(){
    bufferMOSI[0] = 0xE1;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: flush_rx(){
    bufferMOSI[0] = 0xE2;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: reuse_tx_pl(){
    bufferMOSI[0] = 0xE3;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: activate(){
    bufferMOSI[0] = 0x50;
    bufferMOSI[1] = 0x73;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

char SensorNRF24L01 :: r_rx_pl_wid(){
    bufferMOSI[0] = 0x60;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 1);
    csn.write(1);
    return bufferMISO[0];
}

void SensorNRF24L01 :: w_ack_payload(char * dataAck, char longitud){
    bufferMOSI[0] = 0xA8;
    for(char i = 0; i < longitud; i++){
        bufferMOSI[0+1] = *dataAck;
        dataAck ++;
    }
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: w_tx_payload_no_ack(char * dataTransmit, char longitud){
    bufferMOSI[0] = 0xB0;
    for(char i = 0; i < longitud; i++){
        bufferMOSI[i+1] = *dataTransmit;
        dataTransmit ++;
    }
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, longitud + 1, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: nop(){
    bufferMOSI[0] = 0xFF;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 0);
    csn.write(1);
}

//-------------------------------------------------------------------
//              Configuraciones
//-------------------------------------------------------------------

void SensorNRF24L01 :: cambiarDeModo(char mod){
    switch(mod){
        case char(modoPowerDown) :
            leerRegistro(0x00, 1);
            bufferMOSI[0] = 0x20 | 0x00;
            bufferMOSI[1] = (bufferMISO[1] & 0xFC);
            break;
        case char(modoStandbyI) :
            ce.write(0);
            leerRegistro(0x00, 1);
            bufferMOSI[0] = 0x20 | 0x00;
            bufferMOSI[1] = (bufferMISO[1] & 0xFC) | 0x02;
            break;
        case char(modoStandbyII) :
            ce.write(1);
            leerRegistro(0x00, 1);
            bufferMOSI[0] = 0x20 | 0x00;
            bufferMOSI[1] = (bufferMISO[0] & 0xFC) | 0x02;
            break;
    }
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: modoReceptor(char * data, char longitud, char tipoRX){
    ce.write(1);
    if(tipoRX == responderConFIFO){
        w_ack_payload(data, longitud);
    }
    leerRegistro(0x00, 1);
    bufferMOSI[0] = 0x20 | 0x00;
    bufferMOSI[1] = (bufferMISO[1] & 0xFC) | 0x03;

    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: modoTransmisor(char * data, int longitud, char tipoTX){
    ce.write(1);
    switch(tipoTX){
        case char(plasmarFIFOtx) :
            w_tx_payload(data, longitud);
            break;
        case char(plasmarFIFOsinAck) :
            configFeature(deshabilitar, deshabilitar, habilitar);
            w_tx_payload_no_ack(data, longitud);
            break;
    }
    leerRegistro(0x00, 1);
    bufferMOSI[0] = 0x20 | 0x00;
    bufferMOSI[1] = (bufferMISO[1] & 0xFC) | 0x02;
    
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: reflejarInterrupcionPor(char rxDr, char txDs, char maxRt){
    leerRegistro(0x00, 1);
    bufferMOSI[0] = 0x20 | 0x00;
    bufferMOSI[1] = (bufferMISO[1] & 0x0F) | (rxDr << 6) | (txDs << 5) | (maxRt << 4);
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: configCRC(char hab, char numBytes){
    leerRegistro(0x00, 1);
    bufferMOSI[0] = 0x20 | 0x00;
    bufferMOSI[1] = (bufferMISO[1] & 0x73) | (hab << 3) | numBytes;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: habilitarAutoAck(char pipe0, char pipe1, char pipe2, char pipe3, char pipe4, char pipe5){
    bufferMOSI[0] = 0x20 | 0x01;
    bufferMOSI[1] = (pipe5 << 5) | (pipe4 << 4) | (pipe3 << 3) | (pipe2 << 2) | (pipe1 << 1) | pipe0;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: habilitarRXaddresses(char pipe0, char pipe1, char pipe2, char pipe3, char pipe4, char pipe5){
    bufferMOSI[0] = 0x20 | 0x02;
    bufferMOSI[1] = (pipe5 << 5) | (pipe4 << 4) | (pipe3 << 3) | (pipe2 << 2) | (pipe1 << 1) | pipe0;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: setAddressWidths(char width){
    bufferMOSI[0] = 0x20 | 0x03;
    bufferMOSI[1] = width;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: automaticRetransmission(char timeRetransmission, char countRetransmission){
    bufferMOSI[0] = 0x20 | 0x04;
    bufferMOSI[1] = (timeRetransmission << 4) | countRetransmission;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: channel(char canal){
    bufferMOSI[0] = 0x20 | 0x05;
    bufferMOSI[1] = canal;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: configTransmission(char dataRateTx, char powerTx, char gainLNA){
    bufferMOSI[0] = 0x20 | 0x06;
    bufferMOSI[1] = dataRateTx | powerTx | gainLNA;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

char SensorNRF24L01 :: getStatus(char val){
    bufferMOSI[0] = 0x07;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 2);
    csn.write(1);
    val &= bufferMISO[1];
    return val;
}

char SensorNRF24L01 :: observeTX(){
    bufferMOSI[0] = 0x08;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 2);
    csn.write(1);
    return bufferMISO[1];
}

bool SensorNRF24L01 :: getCarrierDetect(){
    bufferMOSI[0] = 0x09;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 2);
    csn.write(1);
    return bufferMISO[1];
}

void SensorNRF24L01 :: setAddressRX(char pipe, long long dir){
    bufferMOSI[0] = 0x20 | pipe;
    if((pipe == addressPipe0) || (pipe == addressPipe1)){
        for(char i = 1; i <= 5; i++){
            bufferMOSI[i] = char((dir >> (8 * (i - 1))) & 0xFF);
        }
        csn.write(0);
        comunicacionSPI.write(bufferMOSI, 6, bufferMISO, 0);
        csn.write(1);
    }else{
        bufferMOSI[1] = char(dir & 0xFF);
        csn.write(0);
        comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
        csn.write(1);
    }
}

void SensorNRF24L01 :: setAddressTX(long long dir){
    bufferMOSI[0] = 0x20 | 0x10;
    for(char i = 1; i <= 5; i++){
        bufferMOSI[i] = char((dir >> (8 * (i - 1))) & 0xFF);
    }
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 6, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: setNumberBytesPipe(char pipe, char num){
    bufferMOSI[0] = 0x20 | pipe;
    bufferMOSI[1] = num;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

char SensorNRF24L01 :: getFIFOstatus(){
    bufferMOSI[0] = 0x17;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 1, bufferMISO, 2);
    csn.write(1);
    return bufferMISO[1];
}

void SensorNRF24L01 :: cargaDinamica(char pipe0, char pipe1, char pipe2, char pipe3, char pipe4, char pipe5){
    bufferMOSI[0] = 0x20 | 0x1C;
    bufferMOSI[1] = (pipe5 << 5) | (pipe4 << 4) | (pipe3 << 3) | (pipe2 << 2) | (pipe1 << 1) | pipe0;
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}

void SensorNRF24L01 :: configFeature(char cargaDyn, char cargaConACk, char wTXpayloadNoAck){
    bufferMOSI[0] = 0x20 | 0x1D;
    bufferMOSI[1] = (cargaDyn << 2) | (cargaConACk << 1) | (wTXpayloadNoAck);
    csn.write(0);
    comunicacionSPI.write(bufferMOSI, 2, bufferMISO, 0);
    csn.write(1);
}