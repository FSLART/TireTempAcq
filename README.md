# TireTempAcq

Firmware de teste da placa STM32F103CBT6. Usa o I2C1 a 100 kHz em PB6 (SCL)
e PB7 (SDA), com pull-ups externos a 3,3 V. O LED D4 em PB1 muda de estado
a cada leitura válida.

## Oito RN4871 e Raspberry Pi 5

Cada RN4871 é um periférico BLE. O Raspberry Pi 5 é o central e recebe
os dados dos oito periféricos através de ligações BLE diretas em estrela.

A placa liga a USART1 ao RN4871 a 115200 baud, 8N1, sem controlo de fluxo.
PA9 (TX) vai ao pino 7 (UART_RX) do RN4871 e PA10 (RX) vem do pino 8 (UART_TX).
O esquema alimenta o módulo a 3,3 V e liga o reset e a seleção de modo
por resistências na própria placa.

O firmware lê o nome com `GN`. Se for diferente de `RN4871_NAME`, definido
em `Core/Inc/rn4871.h`, envia `SN,<nome>` e `R,1` e volta a ler o nome.
Usa uma build com o identificador certo em cada placa, de `Tire01` a
`Tire08`. O nome por omissão é `Tire01`.

1. Num módulo de fábrica, ativa o serviço UART transparente em modo de
   comandos com `SS,C0` e `R,1`. Usa `$$$` sem Enter para entrar no modo
   de comandos e retorno de carro depois de cada comando. A operação
   `SS` repõe a tabela de serviços, por isso prepara os serviços
   predefinidos antes de criar serviços personalizados.
2. No Pi, confirma que os módulos anunciam com
   `bluetoothctl --timeout 10 scan on`. Com BlueZ e Bleak, faz a descoberta
   uma vez, liga com o objeto `BLEDevice` de cada módulo e subscreve
   notificações na característica
   `49535343-1e4d-4bd9-ba61-23c647249616` (Transparent UART TX).
3. Mantém um buffer por nó e processa cada linha completa quando chegar
   `\n`. Uma notificação BLE pode conter apenas parte da linha. Usa
   `seq` para detetar saltos na sequência.
4. Valida primeiro um nó, depois dois e finalmente oito, porque o
   limite de ligações ativas depende do adaptador.

Exemplo de linha para o MLX90614 a 23,4 °C no objeto:

```json
{"node":"Tire01","seq":42,"sensor":"MLX90614","ambient_c10":221,"object_c10":234}
```

O MLX90641 envia `pixels_c10` como 12 linhas de 16 valores. Todas as
temperaturas em campos `_c10` são décimos de grau Celsius. A USART1 transmite
por DMA1, canal 4, em blocos de 20 bytes separados por pelo menos 30 ms.
Este ritmo limita as rajadas quando o módulo está ligado sem RTS/CTS. A
aquisição térmica continua enquanto a linha está a ser enviada e a próxima
linha usa a amostra disponível após o envio. Se o enlace fechar, o
firmware descarta o quadro em trânsito. O Pi deve limpar o buffer desse
nó na desconexão.

[Guia do RN4870/71](https://ww1.microchip.com/downloads/en/devicedoc/rn4870-71-bluetooth-low-energy-module-user-guide-ds50002466c.pdf#page=61) · [Ligações simultâneas no Bleak](https://bleak.readthedocs.io/en/stable/api/client.html)

## Teste no STM32CubeIDE

1. Importa o projeto existente e faz build da configuração **Debug**.
2. Inicia o **Debug** pelo ST-LINK, faz **Resume** e adiciona
   `sensor_test` às **Live Expressions**.
3. Confirma `state = TEST_OK` e que `samples` aumenta. Aproxima a mão do
   sensor e observa a alteração em `object_c`.

| Endereço I2C de 7 bits | Leitura |
| --- | --- |
| `0x5A` (MLX90614) | `ambient_c` (temperatura do sensor) e `object_c` (temperatura do objeto), com validação PEC. |
| `0x33` (MLX90641) | `ambient_c`, `pixels_c[linha][coluna]` (12 × 16), `min_c`, `max_c` e `sensor_vdd`. `object_c` mostra o pixel `[6][8]`. |

`errors` conta as falhas e `hal_error` guarda o código HAL da última falha.
`scl` e `sda` mostram os níveis medidos no arranque ou após uma falha. Os dados
de temperatura são da última amostra válida. O MLX90641 usa a biblioteca
[Melexis MLX90641](https://github.com/melexis/mlx90641-library/tree/3c94aa87384e2cb2afc05b2f2b961ed1c8c87e04)
para aplicar a calibração de fábrica.

## Visualizador térmico por ST-LINK

Liberta o ST-LINK com **Disconnect** no CubeProgrammer ou fechando
a sessão Debug do CubeIDE. Na raiz do projeto, abre o visualizador com
Python 3 (Tkinter) e usa a lista **Sensor** na janela:

```powershell
python thermal_viewer.py
```

**MLX90620** abre por omissão com a matriz de 16×4. O Python compila um
leitor temporário com as ferramentas `arm-none-eabi`, carrega-o na RAM
através do STM32CubeProgrammer e converte as leituras com a calibração do
sensor. A aplicação em flash volta a arrancar ao sair deste modo. O teste
em RAM interrompe a aplicação na placa enquanto está ativo. Se a ligação
SWD estiver indisponível, a janela volta a tentar automaticamente.

**MLX90641** mostra 16×12 a partir da estrutura `sensor_test` do firmware
do projeto. Compila e carrega esse firmware antes de escolher o sensor.
Usa o ELF exato da build em execução. Podes abrir diretamente este modo:

```powershell
python thermal_viewer.py Debug/TireTempAcq.elf
```

O MLX90620 mede e atualiza o visor quatro vezes por segundo. No modo
MLX90641, o visor consulta a RAM a 10 Hz e a frequência de imagens novas
depende da cadência do firmware. O ST-LINK usa SWD a 4 MHz por omissão.
Usa `--range MIN MAX` para ajustar a escala de cores, `--swd-khz` para
a frequência SWD, e `--openocd` ou `--cube-programmer` para indicar o
caminho dos respetivos executáveis quando necessário.

## Ensaio na placa

O barramento respondeu apenas em `0x5A`, de acordo com o MLX90614 do esquema.
O firmware de teste em RAM registou 115 leituras válidas e zero erros, com
24,31 °C no sensor e 21,51 °C no objeto. A leitura da matriz a `0x33` precisa
de um MLX90641 para ser validada em bancada.
