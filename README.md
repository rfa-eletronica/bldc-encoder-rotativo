# Motor BLDC como Encoder Rotativo

Este repositório reúne os códigos-fonte de um sistema que utiliza um motor brushless (BLDC) trifásico comum como encoder rotativo. Em vez de usar um potenciômetro ou encoder mecânico tradicional, o microcontrolador lê diretamente as três fases do motor (U, V e W) pelo ADC, calcula a média comum para eliminar ruído e aplica histerese para formar um "Hall virtual" de 3 bits, identificando posição e sentido com 6 passos por ciclo elétrico.

A leitura do encoder roda em uma tarefa dedicada (FreeRTOS) com prioridade acima do `loop()`, garantindo boa resposta mesmo com a atualização da tela OLED.

## Projetos inclusos

O repositório está dividido em três exemplos práticos para Arduino IDE, cada um em sua respectiva pasta:

* **bldc_volume_meia_lua** (`bldc_volume_meia_lua/bldc_volume_meia_lua.ino`): Controle visual de volume em formato de arco (0% a 100%) com animação suavizada por mola. O botão zera o valor.

* **bldc_menu_rolante** (`bldc_menu_rolante/bldc_menu_rolante.ino`): Menu com rolagem contínua (estilo iOS), efeito de mola e imantação automática no item mais próximo ao parar de girar. O botão seleciona o item atual.

* **bldc_mini_pong** (`bldc_mini_pong/bldc_mini_pong.ino`): Mini Pong solo com placar e recorde, onde o giro do motor controla a raquete. O botão reinicia a partida após o fim de jogo (ou aguarda 3 segundos).

## Requisitos de hardware e bibliotecas

* **Placa utilizada:** Franzininho WiFi LAB01 (baseada no **ESP32-S2**), mas o projeto pode ser adaptado para outros microcontroladores com entradas ADC.
* **Motor:** Motor BLDC trifásico com fio comum/neutro acessível (ex: motores de HD antigo).
* **Display:** OLED SSD1306 128x64 I2C (endereço `0x3C`).
* **Botão:** Push-button (já integrado como Botão 3 na Franzininho WiFi LAB01).

### Bibliotecas necessárias

Instale as bibliotecas abaixo pelo Gerenciador de Bibliotecas da Arduino IDE:

* `Adafruit GFX Library`
* `Adafruit SSD1306`

*(A biblioteca `Wire.h` já vem instalada por padrão no pacote do ESP32).*

## Pinagem

Os projetos foram desenvolvidos e testados no **ESP32-S2 da Franzininho WiFi LAB01**, mas podem ser adaptados para outros microcontroladores ajustando os `#define` no topo de cada código.

### Pinagem usada nos projetos

| Componente / Sinal | Constante no Código | Pino (ESP32-S2 / LAB01) | Observação |
| :--- | :--- | :--- | :--- |
| Fase U do motor BLDC | `PIN_U` | `GPIO 1` | Entrada analógica (ADC) |
| Fase V do motor BLDC | `PIN_V` | `GPIO 2` | Entrada analógica (ADC) |
| Fase W do motor BLDC | `PIN_W` | `GPIO 3` | Entrada analógica (ADC) |
| Comum (COM) do motor BLDC | `PIN_COM` | `GPIO 17` | Saída DAC (`DAC_COM = 128`) para polarização |
| Display OLED (SDA) | `OLED_SDA` | `GPIO 8` | Barramento I2C (1 MHz) |
| Display OLED (SCL) | `OLED_SCL` | `GPIO 9` | Barramento I2C (1 MHz) |
| Botão de ação | `PIN_BTN` | `GPIO 5` | Botão 3 da placa (`INPUT_PULLUP`, ativo em `LOW`) |

**Nota para adaptação em outros microcontroladores:**
* Se o microcontrolador escolhido não possuir saída DAC (como ESP32-C3, ESP32-S3 ou Arduino Uno), altere `#define BIAS_DAC 0` no código e polarize o fio `COM` do motor na metade da tensão de referência do ADC usando um divisor resistivo externo.
* Em placas sem FreeRTOS (como Arduino Uno/Nano), será necessário adaptar a função `tarefaEncoder()` para rodar via interrupção de timer ou diretamente no `loop()`.

## Como usar

1. Faça o download deste repositório (**Code > Download ZIP**) ou clone via terminal:

   ```bash
   git clone https://github.com/seu-usuario/seu-repositorio.git
   ```

2. Extraia os arquivos e abra a pasta do exemplo desejado.
3. Abra o arquivo `.ino` na **Arduino IDE**.
4. Instale as bibliotecas `Adafruit GFX` e `Adafruit SSD1306`.
5. Selecione a placa **Franzininho WiFi** (ou a placa correspondente ao seu microcontrolador) e a porta COM correta.
6. Faça o upload do código. Ao ligar, **não mexa no motor** durante a mensagem de calibração inicial na tela.

## Dicas de calibração e ajustes

* **Sentido de rotação invertido:** Altere `#define INVERTER false` para `true` no topo do código (ou inverta duas fases do motor).
* **Sensibilidade e ruído:** Caso o encoder perca passos ou dispare sozinho, ajuste `#define HISTERESE 15` (em contagens do ADC).
* **Tela piscando ou falhando:** O barramento I2C está configurado em 1 MHz (`I2C_HZ 1000000UL`) para maior taxa de quadros. Se o seu display OLED não suportar essa velocidade, reduza para `400000UL`.
* **Depuração:** Abra o Monitor Serial em `115200` baud para visualizar em tempo real os valores de U, V, W, nível comum, contagem de passos, FPS da tela e frequência de leitura do encoder.

## Licença

Este projeto é distribuído de forma aberta para fins de estudo e experimentação. Sinta-se à vontade para baixar, modificar e adaptar para os seus próprios projetos.