#ifndef _COMPONENTE_NRF24L01_H_
    #define _COMPONENTE_NRF24L01_H_

    #include "mbed.h"

    class SensorNRF24L01{
        private:
            SPI comunicacionSPI;
            DigitalOut ce;
            DigitalOut csn;

            void escribirRegistro(char reg, char * datos, char longitud_w);
            void leerRegistro(char reg, char longitud_r);

        public:
            SensorNRF24L01(PinName cambio, PinName selector, PinName mosi, PinName miso, PinName sclk) 
                : ce(cambio, 0), csn(selector, 1), comunicacionSPI(mosi, miso, sclk){
                    comunicacionSPI.format(8, 0);
                    comunicacionSPI.frequency(8000000);
                    activate();
                }

            //-------------------------------------------------------
            //          Comandos
            //-------------------------------------------------------
            void r_rx_payload(char * dataReceive, char longitud);
            void w_tx_payload(char * dataTransmit, char longitud);
            void flush_tx();
            void flush_rx();
            void reuse_tx_pl();
            void activate(void);
            char r_rx_pl_wid();
            void w_ack_payload(char * dataAck, char longitud);
            void w_tx_payload_no_ack(char * dataTransmit, char longitud);
            void nop();
            //-------------------------------------------------------
            //          Registros
            //-------------------------------------------------------
            #define modoPowerDown   0x10
            #define modoStandbyI    0x20
            #define modoStandbyII   0x30
                void cambiarDeModo(char mod);

            #define responderNormal     0x1E
            #define responderConFIFO    0x2E
                void modoReceptor(char * data, char longitud, char tipoRX);

            #define plasmarFIFOtx   0xE1
            #define plasmarFIFOsinAck    0xE2
                void modoTransmisor(char * data, int longitud, char tipoTX);

            #define active      0x00
            #define unactive    0x01
                void reflejarInterrupcionPor(char rxDr, char txDs, char maxRt);
                void cargaDinamica(char pipe0, char pipe1, char pipe2, char pipe3, char pipe4, char pipe5);
            
            #define deshabilitar 0x00
            #define habilitar    0x01
                void habilitarAutoAck(char pipe0, char pipe1, char pipe2, char pipe3, char pipe4, char pipe5);
                void habilitarRXaddresses(char pipe0, char pipe1, char pipe2, char pipe3, char pipe4, char pipe5);
                void configFeature(char cargaDyn, char cargaConACk, char wTXpayloadNoAck);
                #define unByteCRC       0x00
                #define dosByteCRC      0x04
                    void configCRC(char hab, char numBytes);

            #define addressWidths3bytes   0x01
            #define addressWidths4bytes   0x02
            #define addressWidths5bytes   0x03
                void setAddressWidths(char width);

            //retransmitDelay de 250us(0b0000) a 4000us(0b1111)
            //countRetransmission de 0 hasta 15
            void automaticRetransmission(char timeRetransmission, char countRetransmission);

            void channel(char canal);

            #define airDataRate1Mbps    0x00
            #define airDataRate2Mbps    0x08
            #define powerTx_18dbm       0x00
            #define powerTx_12dbm       0x02
            #define powerTx_6dbm        0x04
            #define powerTx0dbm         0x06
            #define lnaGainActive       0x01
            #define lnaGainUnactive     0x00
                void configTransmission(char dataRateTx, char powerTx, char gainLNA);

            #define tx_full     0x01
            #define rx_p_no     0x0E
            #define max_rt      0x10
            #define tx_ds       0x20
            #define rx_dr       0x40
                char getStatus(char val);

            char observeTX();

            bool getCarrierDetect();

            #define addressPipe0    0x0A
            #define addressPipe1    0x0B
            #define addressPipe2    0x0C
            #define addressPipe3    0x0D
            #define addressPipe4    0x0E
            #define addressPipe5    0x0F
                void setAddressRX(char pipe, long long dir);

            void setAddressTX(long long dir);

            #define bytesPipe0      0x11
            #define bytesPipe1      0x12
            #define bytesPipe2      0x13
            #define bytesPipe3      0x14
            #define bytesPipe4      0x15
            #define bytesPipe5      0x16
                void setNumberBytesPipe(char pipe, char num);
 
            char getFIFOstatus();
    };

#endif