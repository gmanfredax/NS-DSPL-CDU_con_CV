void softwareReset( uint8_t prescaller) {
  // start watchdog with the provided prescaller
  wdt_enable( prescaller);
  // wait for the prescaller time to expire
  // without sending the reset signal by using
  // the wdt_reset() method
  while(1) {}
}

// restore the configuration from EEPROM
void readConfigFromStorage() {
  int currentAddress = 20;
  for(int i = 0; i < IOPINS; i++) {
    pinInfo[i].dccAddress = LocoNetSV.readSVStorage(currentAddress);
    pinInfo[i].isInput = LocoNetSV.readSVStorage(currentAddress+1);
    pinInfo[i].deviceType = LocoNetSV.readSVStorage(currentAddress+2);
    pinInfo[i].isEnabled = LocoNetSV.readSVStorage(currentAddress+3);
    currentAddress += sizeof(PinInfo);
  }

  sensDistance[0] = LocoNetSV.readSVStorage(56);
  sensDistance[1] = LocoNetSV.readSVStorage(57);
  sensDistance[2] = LocoNetSV.readSVStorage(58);
  sensDistance[3] = LocoNetSV.readSVStorage(59);

  Serial.println(("- Configurazione caricata dalla EEPROM"));
}

void notifySVChanged(uint16_t Offset) {

  if (Offset >= SV_ADDR_SENSOR1_LNADR and Offset <= SV_ADDR_SENSOR4_SENSDISTANCE) {
    //sensorsNumber = LocoNetSV.readSVStorage(SV_ADDR_NUM_SENSORS) ;
    Serial.print("CV "); Serial.print(Offset); Serial.print(" aggiornata. Nuovo valore: "); Serial.println(LocoNetSV.readSVStorage(Offset));
    readConfigFromStorage();
    softwareReset(WDTO_60MS);
  } else if (Offset == SV_ADDR_CHANGE_ID_L) {
    Serial.print("CV "); Serial.print(Offset); Serial.print(" aggiornata. Nuovo valore: "); Serial.println(LocoNetSV.readSVStorage(Offset));
    changeSensorAddress();
    readConfigFromStorage();
    softwareReset(WDTO_60MS);
  }
}

void changeSensorAddress() {
  uint8_t adrLo = LocoNetSV.readSVStorage(SV_ADDR_CHANGE_ID_L) ;
  uint8_t adrHi = LocoNetSV.readSVStorage(SV_ADDR_CHANGE_ID_H) ;
  uint8_t address = ((adrHi * 256 + adrLo) * 10);

  EEPROM.put(SV_ADDR_SENSOR1_LNADR-2, address + 1);
  EEPROM.put(SV_ADDR_SENSOR2_LNADR-2, address + 2);
  EEPROM.put(SV_ADDR_SENSOR3_LNADR-2, address + 3);
  EEPROM.put(SV_ADDR_SENSOR4_LNADR-2, address + 4);
  EEPROM.put(SV_ADDR_PLIV_LNADR-2, address + 5);
  EEPROM.put(SV_ADDR_MOT1_LNADR-2, address + 6);
  EEPROM.put(SV_ADDR_MOT2_LNADR-2, address + 7);
  EEPROM.put(SV_ADDR_MOT3_LNADR-2, address + 8);
  EEPROM.put(SV_ADDR_MOT4_LNADR-2, address + 9);
}

void setFactoryDefault() {

  EEPROM.put(SV_ADDR_NODE_ID_L-2, SV_ADDR_NODE_ID_L);
  EEPROM.put(SV_ADDR_NODE_ID_H-2, SV_ADDR_NODE_ID_H);

  EEPROM.put(SV_ADDR_SERIAL_NUMBER_L-2, VALUE_SERIAL_NUMBER_L) ;
  EEPROM.put(SV_ADDR_SERIAL_NUMBER_H-2, VALUE_SERIAL_NUMBER_H) ;

  EEPROM.put(SV_ADDR_MANUFACTURER_ID-2, VALUE_MANUFACTURER_ID) ;
  EEPROM.put(SV_ADDR_DEVELOPER_ID-2, VALUE_DEVELOPER_ID) ;
  
  EEPROM.put(SV_ADDR_PRODUCT_ID_L-2, VALUE_PRODUCT_ID_L) ;
  EEPROM.put(SV_ADDR_PRODUCT_ID_H-2, VALUE_PRODUCT_ID_H) ;
  
  //EEPROM.put(SV_ADDR_NUM_SENSORS, VALUE_NUM_SENSORS) ;
  
  EEPROM.put(SV_ADDR_ADDR_SENSORS_L-2, VALUE_ADDR_SENSORS_L) ;
  EEPROM.put(SV_ADDR_ADDR_SENSORS_H-2, VALUE_ADDR_SENSORS_H) ;

  EEPROM.put(SV_ADDR_CHANGE_ID_L-2, VALUE_CHANGE_ID_L) ;
  EEPROM.put(SV_ADDR_CHANGE_ID_H-2, VALUE_CHANGE_ID_H) ;

  EEPROM.put(SV_ADDR_AUXILIARY-2, VALUE_AUXILIARY) ;

  uint8_t adrLo = LocoNetSV.readSVStorage(SV_ADDR_CHANGE_ID_L) ;
  uint8_t adrHi = LocoNetSV.readSVStorage(SV_ADDR_CHANGE_ID_H) ;
  uint8_t address = ((adrHi * 256 + adrLo) * 10);

  EEPROM.put(SV_ADDR_SENSOR1_LNADR-2, address + 1);
  EEPROM.put(SV_ADDR_SENSOR1_ISINPUT-2, 1);
  EEPROM.put(SV_ADDR_SENSOR1_TYPE-2, DEV_SENSOR);
  EEPROM.put(SV_ADDR_SENSOR1_ENABLED-2, 1);
  EEPROM.put(SV_ADDR_SENSOR2_LNADR-2, address + 2);
  EEPROM.put(SV_ADDR_SENSOR2_ISINPUT-2, 1);
  EEPROM.put(SV_ADDR_SENSOR2_TYPE-2, DEV_SENSOR);
  EEPROM.put(SV_ADDR_SENSOR2_ENABLED-2, 1);
  EEPROM.put(SV_ADDR_SENSOR3_LNADR-2, address + 3);
  EEPROM.put(SV_ADDR_SENSOR3_ISINPUT-2, 1);
  EEPROM.put(SV_ADDR_SENSOR3_TYPE-2, DEV_SENSOR);
  EEPROM.put(SV_ADDR_SENSOR3_ENABLED-2, 1);
  EEPROM.put(SV_ADDR_SENSOR4_LNADR-2, address + 4);
  EEPROM.put(SV_ADDR_SENSOR4_ISINPUT-2, 1);
  EEPROM.put(SV_ADDR_SENSOR4_TYPE-2, DEV_SENSOR);
  EEPROM.put(SV_ADDR_SENSOR4_ENABLED-2, 1);

  EEPROM.put(SV_ADDR_PLIV_LNADR-2, address + 5);
  EEPROM.put(SV_ADDR_PLIV_ISINPUT-2, 0);
  EEPROM.put(SV_ADDR_PLIV_TYPE-2, DEV_PLIVELLO);
  EEPROM.put(SV_ADDR_PLIV_ENABLED-2, 0);

  EEPROM.put(SV_ADDR_MOT1_LNADR-2, address + 6);
  EEPROM.put(SV_ADDR_MOT1_ISINPUT-2, 0);
  EEPROM.put(SV_ADDR_MOT1_TYPE-2, DEV_TURNOUT);
  EEPROM.put(SV_ADDR_MOT1_ENABLED-2, 0);
  EEPROM.put(SV_ADDR_MOT2_LNADR-2, address + 7);
  EEPROM.put(SV_ADDR_MOT2_ISINPUT-2, 0);
  EEPROM.put(SV_ADDR_MOT2_TYPE-2, DEV_TURNOUT);
  EEPROM.put(SV_ADDR_MOT2_ENABLED-2, 0);
  EEPROM.put(SV_ADDR_MOT3_LNADR-2, address + 8);
  EEPROM.put(SV_ADDR_MOT3_ISINPUT-2, 0);
  EEPROM.put(SV_ADDR_MOT3_TYPE-2, DEV_TURNOUT);
  EEPROM.put(SV_ADDR_MOT3_ENABLED-2, 0);
  EEPROM.put(SV_ADDR_MOT4_LNADR-2, address + 9);
  EEPROM.put(SV_ADDR_MOT4_ISINPUT-2, 0);
  EEPROM.put(SV_ADDR_MOT4_TYPE-2, DEV_TURNOUT);
  EEPROM.put(SV_ADDR_MOT4_ENABLED-2, 0);

  EEPROM.put(SV_ADDR_SENSOR1_SENSDISTANCE-2, 50);
  EEPROM.put(SV_ADDR_SENSOR2_SENSDISTANCE-2, 50);
  EEPROM.put(SV_ADDR_SENSOR3_SENSDISTANCE-2, 50);
  EEPROM.put(SV_ADDR_SENSOR4_SENSDISTANCE-2, 50);

  Serial.println("Reset Completato. Riavviare per applicare le modifiche!");
}

// print the current configuration
void printConfiguration() {

  Serial.println(("Configurazione corrente:"));
  Serial.println();

  for(int i = 0; i < IOPINS; i++) {

    Serial.print(("I/O ")); Serial.print(i + 1); Serial.print("\t");
    Serial.print(("Addr: ")); Serial.print(pinInfo[i].dccAddress); Serial.print("  ");
    Serial.print(("Type: ")); pinInfo[i].isInput ? Serial.print(("INPUT")) : Serial.print(("OUTPUT")); Serial.print("  ");
    Serial.print(("Device: ")); 
    if(pinInfo[i].deviceType == DEV_TURNOUT) Serial.print(("SCAMBIO"));
    else if(pinInfo[i].deviceType == DEV_SENSOR) Serial.print(("SENSORE")); 
    else if(pinInfo[i].deviceType == DEV_SENSORTOF) Serial.print(("SENSORE TOF"));    
    else if(pinInfo[i].deviceType == DEV_MSENSOR) Serial.print("MSENSOR"); 
    else Serial.print(("PLIVELLO"));
    Serial.print("  ");
    if(pinInfo[i].deviceType == DEV_TURNOUT or pinInfo[i].deviceType == DEV_PLIVELLO) { Serial.print(("Direction: ")); isPinStraight[i] ? Serial.print(F("STRAIGHT")) : Serial.print(F("DIVERGING")); Serial.print("  ");} 
    else { Serial.print(("State: ")); isPinStraight[i] ? Serial.print(("OFF")) : Serial.print(("ON")); Serial.print("  ");}
    Serial.print(("ENABLED: ")); pinInfo[i].isEnabled ? Serial.print(("YES")) : Serial.print(("NO")); Serial.print("\n");
  }
}
