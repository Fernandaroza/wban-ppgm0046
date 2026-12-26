# Testes dos nós sensores com ESP32

Os sketches deste diretório cobrem os sensores dos nós da topologia. O
`ble_dashboard.py` é um monitor BLE local para validar os nós de pulso e braço.

## Organização

```text
nodes/
├── pulse_node/
│   └── pulse_node.ino       # MAX30102 + MPU-6050
└── arm_node/
    └── arm_node.ino         # MPU-6050 + EMG SIG

no1_pulso_v2/
└── no1_pulso_v2.ino         # pulso v2: READ contínuo ou OPERATION

no1_pulso_v3/
└── no1_pulso_v3.ino         # pulso v3: métricas PPG validadas no firmware

sensors/
├── max30102/
│   └── max30102.ino
├── mpu6050/
│   └── mpu6050.ino
├── emg/
│   └── emg.ino
└── ad8232/
    └── ad8232.ino
```

Cada pasta é um sketch Arduino completo e independente. Os sketches em
`nodes/` são os firmwares integrados usados por cada ESP32 corporal. Os
sketches em `sensors/` continuam disponíveis para montagem, diagnóstico e
validação isolada de cada módulo. O nome do arquivo `.ino` coincide com o nome
da pasta, portanto basta abrir o arquivo no Arduino IDE, selecionar a placa
ESP32 e enviar.

### Versão para o dashboard: `no1_pulso_v2`

`no1_pulso_v2/no1_pulso_v2.ino` é uma versão independente do nó de pulso,
mantida ao lado do sketch legado. Ela usa a mesma característica BLE e o mesmo
formato de pacote do projeto, mas torna o ciclo de aquisição explícito e separa
os dois testes do dashboard:

- `RUN_MODE = "READ"`: inicia a aquisição e o BLE no boot. `START`, `STOP` e
  uma desconexão não param as medições; pacotes são descartados enquanto não há
  cliente. Use **v2 READ · contínuo** no dashboard.
- `RUN_MODE = "OPERATION"`: inicia em baixo consumo. O dashboard envia `0x01`
  para acordar os sensores e transmitir; `0x00` ou desconexão limpa a fila,
  põe MAX30102/MPU-6050 em espera e volta a anunciar. Use **v2 OPERATION ·
  baixo consumo** no dashboard.

O botão **Limpar / nova sessão** do N1 limpa a captura local e envia `0x02`.
Esse comando reinicia contadores, sequências e pacotes pendentes sem reiniciar
o ESP32. A v2 codifica PPG como valores de 18 bits *little-endian*; o dashboard
mantém a opção **Legacy N1** para o firmware antigo, que usava a outra ordem.

`no1_pulso_v3` usa a mesma aquisição de baixo consumo da v2 e acrescenta um
pacote BLE `type=4` de métricas. Ele só marca BPM/SpO₂ como válidos após uma
janela PPG de 8 segundos com contacto no dedo, baixa movimentação do MPU-6050,
correlação RED/IR e intervalos cardíacos consistentes. Se a qualidade falhar,
o dashboard mostra o motivo em vez de um valor numérico. Selecione **v3 READ ·
métricas validadas** ou **v3 OPERATION · métricas validadas** antes de conectar.

O dashboard grava cada amostra recebida diretamente em `wban_capture.csv` na
pasta do projeto. Para manter a interface responsiva, ele não mostra gráficos
nem uma tabela de dados brutos ao vivo; conserva somente a última janela PPG
necessária para o diagnóstico de BPM/SpO₂. Use **Preparar CSV para download** e
depois **Baixar CSV** para exportar exatamente esse arquivo de captura.

## Relação com a topologia

| Nó sensor | Firmware integrado | Diagnóstico isolado |
|---|---|---|
| Pulso: MAX30102 + MPU-6050 | `nodes/pulse_node/pulse_node.ino` | `sensors/max30102/max30102.ino` e `sensors/mpu6050/mpu6050.ino` |
| Braço: MPU-6050 + EMG analógico | `nodes/arm_node/arm_node.ino` | `sensors/mpu6050/mpu6050.ino` e `sensors/emg/emg.ino` |
| Tórax opcional: AD8232 | ainda não integrado | `sensors/ad8232/ad8232.ino` |

O MPU-6050 usa a mesma configuração nos dois nós. Recomenda-se validar os
sensores separadamente antes de gravar o firmware integrado.

## Arquitetura da WBAN

O projeto forma uma WBAN (*Wireless Body Area Network*) em estrela e de um
salto. Cada nó corporal se comunica diretamente com o coordenador; um nó não
retransmite dados de outro.

```text
MAX30102 ─I2C─┐
MPU-6050 ─I2C─┴─ ESP32 do pulso ────┐
                                      │
EMG SIG ──ADC─┐                       │ BLE
MPU-6050 ─I2C─┴─ ESP32 do braço ─────┼─ Coordenador ─ Gateway ─ Dashboard
                                      │
AD8232 ───ADC─── ESP32 do tórax ─────┘
                  (opcional)
```

Há três níveis que não devem ser confundidos:

1. Sensores comunicam-se localmente com seu ESP32 por I²C ou ADC.
2. Os ESP32 corporais enviam blocos de amostras ao coordenador por BLE.
3. O gateway decodifica, armazena e entrega os dados ao dashboard.

O dashboard não se conecta diretamente aos sensores. Coordenador, gateway e
dashboard estão fora do escopo destes sketches.

## Pinos e taxas

| Sensor | Interface e pinos no ESP32 | Taxa |
|---|---|---:|
| MAX30102 | I2C: SDA 21, SCL 22, endereço `0x57` | 100 Hz |
| MPU-6050 | I2C: SDA 21, SCL 22, endereço `0x68` | 100 Hz |
| EMG genérico | SIG no ADC1 GPIO 34 | 1000 Hz |
| AD8232 | OUTPUT no GPIO 35, LO+ no 32, LO- no 33 | 250 Hz |

MAX30102 e MPU-6050 podem compartilhar SDA e SCL no nó do pulso porque usam
endereços diferentes. Todos os módulos de um nó devem compartilhar GND.

O módulo EMG adotado possui `+VS`, `GND`, `-VS`, `SIG` e outro `GND`: ele exige
alimentação simétrica. O fornecedor não especifica, para esta revisão, os
valores exatos de alimentação nem a tensão máxima de `SIG`. Meça a saída e use
condicionamento ou proteção para garantir de 0 V a 3,3 V no GPIO34 antes de
conectá-lo ao ESP32. A rotina lê o sinal analógico processado de `SIG`; ela não
deve ser descrita como aquisição EMG bruta. Consulte a
[página do módulo](https://www.casadarobotica.com/sensores-modulos/sensores/outros/sensor-de-sinal-eletromiografico-emg-sensor-de-sinal-muscular).

## Modos de execução

Cada firmware possui uma única configuração de modo no início do arquivo:

```cpp
constexpr char RUN_MODE[] = "READ";
```

- `READ` é exclusivo para depuração. Inicializa e estabiliza os sensores, mas
  os nós integrados permanecem em `IDLE` até receberem `START` pelo Monitor
  Serial. Eles usam 460800 baud; os sketches isolados usam 115200 baud. BLE não
  é inicializado.
- `OPERATION` não produz saída serial contínua. O ESP32 anuncia como periférico
  BLE e oferece um servidor GATT. A aquisição começa somente quando o
  coordenador escreve `0x01` na característica de controle e para com `0x00`.

Nos nós integrados, configure o Monitor Serial para enviar uma quebra de linha
e use somente `START` e `STOP`. `START` acorda os sensores e inicia a impressão;
`STOP` interrompe a aquisição e retorna os sensores ao estado de baixo consumo.
Não há comandos de configuração nem saída CSV. Durante a obtenção da linha de
base do EMG, mantenha o músculo relaxado.

Aquisição, agrupamento, timestamp, sequência e codificação são comuns aos dois
modos. Somente o adaptador de saída é selecionado em `setup()`:

```text
Sensor → bloco de amostras → WbanPacket
                              ├── READ      → SerialAdapter
                              └── OPERATION → BleAdapter
```

O `SerialAdapter` decodifica o mesmo array de até 244 bytes entregue à
característica GATT. Assim, `READ` testa o protocolo completo sem depender de
uma conexão BLE. Cada bloco aparece como:

```text
PKT node=2 type=2 seq=17 t0_us=3284000 n=100 bytes=209
SAMPLES 153,158,161,...
DIAG type=EMG baseline=149 last=161 gpio_mv=130 above_baseline=12
```

PPG usa `red/ir`, IMU usa `ax/ay/az/gx/gy/gz`, EMG mostra contagens ADC e ECG
usa `adc:lead_off`. O buffer de transmissão da UART acomoda uma linha completa
para reduzir bloqueios do `loop()` durante a depuração.

Os diagnósticos são impressos depois do pacote. O MAX30102 usa uma janela de
oito segundos e, depois da primeira janela, recalcula a cada quatro segundos
com 50% de sobreposição. O diagnóstico apresenta frequência cardíaca,
estimativa de SpO₂, índice de perfusão, correlação RED/IR e qualidade do sinal.
IMU, EMG e ECG apresentam o estado da última amostra de cada bloco.

### Estados e tarefas dos nós integrados

Os firmwares integrados desacoplam aquisição e transporte com uma fila
FreeRTOS de 24 pacotes:

```text
Tarefa de aquisição → StreamEncoder → fila de WbanPacket → tarefa TX
                                                           ├── SerialAdapter
                                                           └── BleAdapter
```

MAX30102, MPU-6050 e EMG produzem amostras nas próprias cadências mesmo quando
a tarefa de transmissão está ocupada. Se a fila estiver cheia, o pacote é
descartado e a sequência continua avançando; o coletor pode detectar essa
lacuna pelo campo `seq`. Ao iniciar uma nova sessão, as sequências voltam a
zero e qualquer bloco parcial anterior é descartado.

O MPU-6050 continua configurado para 100 Hz, mas uma amostra só é adicionada ao
pacote quando `DATA_RDY_INT`, no registrador `INT_STATUS`, confirma a atualização
dos registradores. No nó do pulso, uma única tarefa de aquisição consulta esse
estado a cada 5 ms e drena o FIFO do MAX30102 a cada 20 ms. Assim, os dois
sensores são atendidos de forma serializada pela mesma tarefa, sem concorrência
entre acessos ao barramento I²C. Essa tarefa possui prioridade maior que a tarefa
de saída, impedindo que a formatação Serial ou uma notificação BLE atrase a
leitura dos sensores.

O controle do nó segue a máquina de estados:

```text
INIT → IDLE → STARTING → STREAMING → STOPPING → IDLE
```

Em `OPERATION`, `0x01` acorda os sensores e inicia a aquisição. `0x00` ou uma
desconexão interrompe as tarefas de aquisição, limpa a fila, coloca o
MAX30102 em *shutdown* e o MPU-6050 em *sleep*. BLE permanece ativo para aceitar
uma nova conexão. No nó do braço, a leitura ADC para em `IDLE`, mas o módulo EMG
continua eletricamente alimentado; desligá-lo de fato exige uma chave de carga
ou MOSFET controlado pelo ESP32.

Ao sair de `IDLE`, o nó do pulso reinicializa a configuração do MAX30102 e
confirma que o FIFO recebeu amostras antes de liberar `STREAMING`. São feitas
até duas tentativas. Se a validação falhar, `READ` informa
`MAX30102 runtime start: FAULT` e o nó continua somente com a IMU.

Em `READ`, os comandos textuais `START` e `STOP` percorrem a mesma máquina de
estados e chamam as mesmas rotinas de despertar e dormir usadas por
`OPERATION`. Isso permite verificar pelo Serial tanto os pacotes quanto o
comportamento de `IDLE` sem precisar de um cliente BLE.

As tarefas da aplicação ficam fixadas no núcleo 1. A pilha BLE do ESP32 usa o
outro núcleo conforme a configuração do Arduino Core. O firmware aceita
operação parcial: se somente um dos sensores falhar na inicialização, o outro
continua produzindo pacotes e o LED sinaliza a falha.

### Evolução futura de baixo consumo

O `IDLE` atual é um estado lógico de economia: as tarefas de aquisição ficam
bloqueadas, a tarefa TX espera a fila e os sensores compatíveis entram em modo
de baixo consumo. FreeRTOS é consistente com essa estratégia porque não há
laços ativos de aquisição enquanto o nó está parado. Fixar tarefas em um núcleo,
porém, organiza a concorrência e não reduz sozinho o consumo de energia.

O firmware ainda não coloca o próprio ESP32 em *light sleep* ou *deep sleep*.
Além disso, o BLE continua ativo em `OPERATION`, o LED acorda periodicamente e
o módulo EMG permanece alimentado. Uma etapa futura deverá:

1. habilitar gerenciamento dinâmico de frequência e *automatic light sleep*;
2. confirmar a compatibilidade de *tickless idle* com BLE, UART e temporização
   de 1 kHz do EMG;
3. reduzir o ciclo de trabalho do LED e ajustar intervalos de advertising e de
   conexão BLE;
4. adicionar chave de carga ou MOSFET para desligar o módulo EMG;
5. medir corrente, latência de despertar e perda de amostras antes e depois de
   cada otimização.

Como o coordenador precisa conseguir encontrar o nó, `OPERATION` não pode usar
*deep sleep* continuamente sem um mecanismo adicional de despertar ou janelas
de advertising.

## BLE/GATT em `OPERATION`

BLE é a tecnologia completa de comunicação. GAP e GATT são partes do padrão
com responsabilidades diferentes:

| Dispositivo | Papel GAP | Papel GATT | Responsabilidade |
|---|---|---|---|
| ESP32 corporal | Periférico | Servidor | anuncia, aceita conexão e mantém os dados |
| Coordenador | Central | Cliente | procura, conecta, escreve comandos e recebe notificações |

GAP trata da descoberta, do anúncio e da conexão. GATT organiza os valores da
aplicação em serviços e características (*characteristics*). No projeto, a
estrutura mantida pelo servidor é:

```text
Serviço WBAN
├── Característica Dados
│   ├── valor: cabeçalho + amostras
│   ├── propriedade: Notify
│   └── CCCD: habilita as notificações no cliente
└── Característica Controle
    ├── valor: 0x01 ou 0x00
    └── propriedade: Write
```

Todos os sketches usam o mesmo serviço e duas características:

| Elemento | UUID | Operação |
|---|---|---|
| Serviço WBAN | `5f2a0001-8c3e-4b1a-9d27-3c1e5a7b9f10` | descoberta |
| Dados | `5f2a0002-8c3e-4b1a-9d27-3c1e5a7b9f10` | `Notify` |
| Controle | `5f2a0003-8c3e-4b1a-9d27-3c1e5a7b9f10` | `Write` |

Os nós anunciam como `WBAN-N1` (pulso, `node_id=1`) e `WBAN-N2` (braço,
`node_id=2`).

O coordenador deve negociar MTU 247, habilitar notificações e então escrever
um byte na característica de controle: `0x01` para iniciar ou `0x00` para
parar. Após desconexão, o nó interrompe a aquisição e volta a anunciar.

Uma sessão segue esta sequência:

```text
ESP32 anuncia o serviço
        ↓
coordenador encontra e conecta
        ↓
coordenador negocia MTU e descobre o serviço
        ↓
coordenador habilita Notify na característica Dados
        ↓
coordenador escreve 0x01 em Controle
        ↓
ESP32 adquire, agrupa e notifica blocos
        ↓
coordenador escreve 0x00 para parar
```

Cada pacote, tanto no Serial quanto em uma notificação, contém um cabeçalho de
9 bytes seguido das amostras:

```text
node_id:u8 | type:u8 | seq:u16_le | t0_us:u32_le | n:u8 | payload
```

Os tipos são PPG `0`, IMU `1`, EMG `2` e ECG `3`. O PPG envia blocos de 20
amostras, com RED e IR em 3 bytes little-endian cada. A IMU envia blocos de 16
amostras com os seis valores brutos `int16` (`ax..gz`). EMG e ECG enviam 100
amostras ADC de 2 bytes por bloco. No ECG, os bits 0..11 guardam o ADC e o bit
15 indica eletrodo desconectado.

| Tipo | Amostras/bloco | Payload | Pacote total | Cadência aproximada |
|---|---:|---:|---:|---:|
| PPG | 20 | 120 bytes | 129 bytes | 5 pacotes/s |
| IMU | 16 | 192 bytes | 201 bytes | 6,25 pacotes/s |
| EMG | 100 | 200 bytes | 209 bytes | 10 pacotes/s |
| ECG | 100 | 200 bytes | 209 bytes | 2,5 pacotes/s |

O projeto usa `Notify`, sem confirmação adicional na camada ATT, para reduzir
o overhead do fluxo contínuo. A camada de enlace BLE ainda pode retransmitir
pacotes, e o coordenador usa `seq` para perceber lacunas que chegam até a
aplicação. As amostras são agrupadas porque uma notificação por amostra
produziria overhead excessivo.

A temporização da aquisição não depende da disponibilidade instantânea do
rádio. Nos nós integrados, tarefas periódicas produzem as amostras, o
`StreamEncoder` forma blocos e a fila desacopla esses blocos do envio BLE. Os
dois sensores de cada nó compartilham um servidor GATT e uma característica de
dados; o campo `type` identifica a origem do pacote.

O campo `t0_us` usa os 32 bits inferiores de `micros()` e volta a zero após
aproximadamente 71,6 minutos. O coletor deve estender esse contador ao detectar
a volta e tratar cada `node_id` separadamente.

## Dados sintéticos

Para testar sem o hardware, altere no início do sketch e recompile:

```cpp
constexpr bool USE_SYNTHETIC_DATA = true;
```

Os geradores produzem:

- MAX30102: PPG vermelho e infravermelho com pulso de aproximadamente 72 bpm;
- MPU-6050: aceleração e rotação periódicas;
- EMG: envoltória muscular processada com contrações periódicas;
- AD8232: forma de onda de ECG simplificada com complexo P-QRS-T.

Volte a constante para `false` antes de medir com o sensor real.

## Verificações rápidas

- MAX30102: os valores devem crescer com o dedo apoiado e mostrar pulsação.
- MPU-6050: parado, o módulo da aceleração deve ficar próximo de 1 g e o
  giroscópio próximo de 0 graus/s.
- EMG: uma contração deve elevar o valor analógico de `SIG` acima da linha de base.
- AD8232: `lead_off=1` indica eletrodo solto.

As tensões exibidas em `READ` são estimativas lineares no GPIO a partir do ADC
de 12 bits e de 3,3 V. Elas não representam a tensão anterior a um eventual
divisor. Para medidas absolutas, calibre o ADC contra um multímetro.

A SpO₂ calculada pelo MAX30102 é uma estimativa não calibrada baseada na razão
AC/DC dos sinais vermelho e infravermelho. A curva de conversão depende do
conjunto óptico, posição, pele, movimento e calibração empírica. Não utilize o
resultado para diagnóstico ou decisões clínicas. Consulte as
[recomendações oficiais da Analog Devices](https://www.analog.com/media/en/technical-documentation/user-guides/max3010x-ev-kits-recommended-configurations-and-operating-profiles.pdf).

No firmware integrado, BPM e SpO₂ somente são publicados quando a janela passa
pelos testes de presença do dedo, faixa do índice de perfusão, correlação entre
RED e IR e regularidade dos intervalos cardíacos. Uma janela rejeitada mostra
`invalid`; isso é preferível a apresentar um número produzido por movimento ou
contato instável.

> Segurança: não faça medições de ECG ou EMG em uma pessoa com o circuito
> conectado a um computador, carregador ou fonte alimentada pela rede sem
> isolamento apropriado. Prefira bateria e isolamento galvânico adequado. Estas
> rotinas são de prototipagem e não são equipamento médico.
