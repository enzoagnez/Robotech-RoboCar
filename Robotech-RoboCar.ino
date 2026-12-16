#include <Arduino.h>
#define CUSTOM_SETTINGS
#define INCLUDE_GAMEPAD_MODULE
#include <DabbleESP32.h>

#include "defines.h"
#include "motor_pid.h"  //Motor A é Direita e Motor B Esquerda

// Velocidades (mesma escala do seguidor de linha)
const int VEL_RETA = 50;
const int VEL_GIRO = 40;

// Variável interna da biblioteca: indica se o celular está conectado
extern bool isDeviceConnected;

bool estavaConectado = false;
bool comandoValido = false;   // só anda depois de receber dados nesta conexão

void mover(int direita, int esquerda) {
  setVelocidade("D", direita);
  setVelocidade("E", esquerda);
}

void setup() {
  Serial.begin(115200);
  pinMode(ledVerde, OUTPUT);   // aceso = celular conectado
  delay(100);
  inicializarMotores();
  mover(0, 0);
  Dabble.begin("Carrinho");    // nome que aparece no app
}

void loop() {
  if (esp32ble.available()) comandoValido = true;
  Dabble.processInput();       // atualiza o estado dos botões
  digitalWrite(ledVerde, isDeviceConnected);

  // Sem conexão: para o carrinho (a biblioteca guarda o último botão)
  if (!isDeviceConnected) {
    mover(0, 0);
    comandoValido = false;
    if (estavaConectado) {
      estavaConectado = false;
      delay(500);
      BLEDevice::startAdvertising();  // permite reconectar sem resetar
    }
    delay(10);
    return;
  }
  estavaConectado = true;

  if      (!comandoValido)           mover(0, 0);
  else if (GamePad.isUpPressed())    mover( VEL_RETA,  VEL_RETA);
  else if (GamePad.isDownPressed())  mover(-VEL_RETA, -VEL_RETA);
  else if (GamePad.isLeftPressed())  mover( VEL_GIRO, -VEL_GIRO);
  else if (GamePad.isRightPressed()) mover(-VEL_GIRO,  VEL_GIRO);
  else                               mover(0, 0);

  delay(10);
}