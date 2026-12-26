# Protocolo WBAN — Fadiga

Especificação usada pelo firmware dos nós (`sensor_node/`), pelo controlador no PC (`controller_pc/`)
e pela dashboard web. Todos os campos multibyte são **little-endian**, structs empacotadas (sem
padding). Justificativa dos parâmetros em [`docs/ARQUITETURA_WBAN.md`](../docs/ARQUITETURA_WBAN.md).

- C: [`c/wban_protocol.h`](c/wban_protocol.h)
- Python: [`py/wban_protocol.py`](py/wban_protocol.py)
- TypeScript: [`ts/wbanProtocol.ts`](ts/wbanProtocol.ts)

## Arquitetura

```
 nó 1 pulso (ESP32) ──BLE──┐
   PPG + IMU               ├──► PC: controlador (central BLE) ──WS──► dashboard web
 nó 2 braço (ESP32) ──BLE──┘                                  └── CSV
   sEMG
```

## UUIDs

Base 128-bit: `5742414e-XXXX-4661-7469-677565000000` ("WBAN" … "Fatigue"), onde `XXXX` é o id curto.

| Id curto | Nome | Onde |
|---|---|---|
| `0100` | Serviço de nó sensor | nós |
| `0101` | PPG (notify) | nó pulso |
| `0102` | IMU (notify) | nó pulso |
| `0103` | sEMG (notify) | nó braço |
| `0110` | Controle do nó (write) | nós |
| `0111` | Node Info (read) | nós |

Os nós expõem também o Device Information `0x180A` (fabricante, modelo, firmware). Os UUIDs
`0200`–`0206` eram do serviço do ESP32-S3 na versão anterior (ver `controller_node/`, legado).

## 1. Frame de nó (Tabela 5 do documento)

Enviado pelos nós em cada notificação (`0101`/`0102`/`0103`).

| Campo | Tipo | Descrição |
|---|---|---|
| `node_id` | u8 | 1 = pulso, 2 = braço |
| `type` | u8 | 0 = PPG, 1 = IMU, 2 = sEMG |
| `seq` | u16 | sequência por (nó, tipo), incrementa a cada frame, com wrap |
| `t0_us` | u32 | relógio do nó (µs desde o boot do nó) da 1ª amostra |
| `n` | u8 | número de amostras |
| `payload` | — | `n` amostras do tipo indicado |

Cabeçalho: 9 bytes. Carga máxima: 235 bytes (MTU 247).

| Tipo | Taxa | Amostra | Bytes/amostra | `n` típico | Frames/s |
|---|---|---|---|---|---|
| PPG | 100 Hz | `u32 red, u32 ir` (contagens do MAX30102, 18 bits) | 8 | 25 | 4 |
| IMU | 50 Hz | `i16 ax, ay, az, gx, gy, gz` (±2 g → 16384 LSB/g; ±250 °/s → 131 LSB/(°/s)) | 12 | 10 | 5 |
| sEMG | 1000 Hz | `u16` contagem ADC 12 bits (0–4095 ↔ 0–3,3 V) da saída RAW do MyoWare | 2 | 100 | 10 |

A frequência de amostragem é implícita pelo tipo; o instante da amostra `i` é `t0_us + i·1e6/fs`.

Um frame descartado pelo próprio nó (fila de transmissão cheia) também consome um `seq`, então o
controlador o contabiliza como perdido, do mesmo modo que uma perda no enlace.

O PPG e a IMU são lidos das FIFOs dos sensores, que amostram com o próprio relógio; o `t0_us`
segue a taxa nominal e é reancorado no relógio do nó quando a diferença passa de dois períodos. O
sEMG é amostrado por timer do nó, e o `t0_us` é o instante real da primeira leitura.

### Controle do nó (`0110`, write / write without response)

| Opcode | Parâmetros | Ação |
|---|---|---|
| `0x01` START | `u32 sync_id` | inicia a aquisição e o streaming; `sync_id` = relógio do controlador (ms), registrado no log do nó junto do relógio local |
| `0x02` STOP | — | interrompe a aquisição e o streaming |
| `0x10` SIM_ACTIVITY | `u8 exercising` | só no firmware de bancada (`*_sim`): etapa para o modelo corporal |
| `0x11` SIM_LOSS | `u8 percent` | só no firmware de bancada: descarta frames antes do envio |

O nó também interrompe o streaming se a conexão cair, e só volta após um novo START.

### Node Info (`0111`, read) — 8 bytes

Lido pelo controlador na associação, antes de se inscrever nos streams.

| Campo | Tipo | Descrição |
|---|---|---|
| `version` | u8 | 2 no firmware v7; o controlador também aceita 1 do v6 |
| `node_id` | u8 | 1 = pulso, 2 = braço |
| `type_mask` | u8 | bit `t` = o nó envia o tipo `t` (pulso `0x03`, braço `0x04`) |
| `flags` | u8 | bit0 = sensores simulados; bit1 = streaming ativo |
| `fw_major`, `fw_minor`, `fw_patch` | u8 ×3 | versão do firmware |
| `reserved` | u8 | 0 |

### Anúncio (advertising) do nó

Dados de anúncio: flags, UUID 128 do serviço `0100` e *manufacturer specific data* de 5 bytes
(`u16 company_id = 0xFFFF` (id reservado do Bluetooth SIG para testes), `u8 'W'`, `u8 node_id`,
`u8 type_mask`). O nome (`WBAN-N1-Pulso` / `WBAN-N2-Braco`) vai na resposta de varredura. A
identidade definitiva vem sempre do Node Info.

### Associação (PC = central)

1. Varredura por anúncios com o serviço `0100`; o `node_id` vem do *manufacturer data* (ou do
   endereço, se passado com `--wrist`/`--arm`). Só procura os nós que ainda não estão conectados.
2. Conexão (o BlueZ escolhe os parâmetros iniciais). Em idle, o v7 pede 100–200 ms e *slave latency* 4;
   ao receber START, pede intervalo **30–50 ms**, latência 0 e timeout de supervisão de 4 s. O nó também pede Data Length Extension (251 B);
   o MTU é negociado pelo BlueZ (o nó aceita até 247).
3. Leitura do Node Info. Rejeita `node_id` diferente do esperado e aceita versões 1 e 2.
4. Inscrição (CCCD) nos streams do `type_mask`; em OPERATION, START só ocorre ao iniciar uma sessão.
5. Em operação, frames cujo `node_id`/`type` não batem com o nó da conexão são descartados
   (contador `rejected`). Se o enlace cai, o nó para de transmitir e o PC volta a procurá-lo.

## 2. Mensagens do controlador

O controlador calcula as mensagens abaixo inteiramente em Python (NumPy/SciPy) e as publica em JSON.
Os formatos binários abaixo permanecem como referência de compatibilidade para clientes BLE legados.

### Features, 1 Hz — 30 bytes

| Campo | Tipo | Unidade / escala |
|---|---|---|
| `version` | u8 | 1 |
| `flags` | u8 | bit0 FC válida, bit1 IMU válida, bit2 sEMG ativo/válido, bit3 baseline pronto, bit4 movimento excessivo (PPG pouco confiável) |
| `t_ms` | u32 | uptime do controlador |
| `hr_x10` | u16 | bpm × 10 |
| `acc_dyn_rms_mg` | u16 | RMS de (\|A\| − 1 g) em mg, janela de 2 s |
| `rep_count` | u16 | repetições na série atual |
| `rep_dur_ms` | u16 | duração média das últimas 5 repetições |
| `emg_rms_x100` | u16 | mV × 100 (janela de 1024 amostras) |
| `emg_mav_x100` | u16 | mV × 100 |
| `emg_mdf_x10` | u16 | frequência mediana em Hz × 10 (média móvel das janelas ativas) |
| `d_hr_x10` | i16 | Δ% vs baseline × 10 (−32768 = indisponível, idem abaixo) |
| `d_rms_x10` | i16 | Δ% vs baseline × 10 |
| `d_mdf_x10` | i16 | Δ% vs baseline × 10 |
| `d_rep_x10` | i16 | Δ% vs baseline × 10 |
| `fatigue_idx` | u8 | 0–100, **índice experimental**; 255 = indisponível |
| `ppg_quality` | u8 | 0–100 |

No WebSocket, `features` também inclui `spo2_pct`, `spo2_reason` e `spo2_experimental`. SpO₂ é calculado
centralmente de RED/IR e é `null` quando contato, perfusão ou movimento tornam a estimativa inválida; não é uso clínico.

### Waveform, ~15 mensagens/s

| Campo | Tipo | Descrição |
|---|---|---|
| `version` | u8 | 1 |
| `stream` | u8 | 0 = PPG IR (AC, invertido, unid. arbitrária), 1 = \|A\| (mg), 2 = envelope sEMG (mV × 10) |
| `seq` | u16 | por stream |
| `t0_ms` | u32 | uptime do controlador da 1ª amostra |
| `rate_hz` | u8 | taxa de amostragem do stream (50) |
| `n` | u8 | número de amostras |
| `samples` | i16[n] | |

### Session, a cada comando + 1 Hz — 17 bytes

| Campo | Tipo | Descrição |
|---|---|---|
| `version` | u8 | 1 |
| `state` | u8 | 0 IDLE, 1 REPOUSO, 2 SÉRIE, 3 INTERVALO, 4 RECUPERAÇÃO, 5 FIM |
| `series_idx` | u8 | série atual / última (1..N), 0 antes da 1ª |
| `series_total` | u8 | N |
| `participant_id` | u16 | |
| `last_rpe` | u8 | 0–20 (Borg 6–20) ou 255 = nenhum |
| `rpe_count` | u8 | quantos RPE registrados na sessão |
| `stage_elapsed_ms` | u32 | |
| `session_elapsed_ms` | u32 | |
| `session_id` | u8 | incrementa a cada START (para distinguir sessões) |

Sequência de etapas (Figura 4): REPOUSO → SÉRIE 1 → INTERVALO 1 → … → SÉRIE N → RECUPERAÇÃO → FIM.
O RPE é coletado antes e após cada série, ou seja, em REPOUSO, INTERVALO e RECUPERAÇÃO.

### Link stats, 1 Hz — 2 + 14·k bytes

| Campo | Tipo |
|---|---|
| `version` | u8 |
| `count` | u8 (k) |
| por nó: `node_id` | u8 |
| `flags` | u8: bit0 dados chegando (frame nos últimos 3 s), bit1 nó com sensores simulados |
| `rssi` | i8 (não usado no PC: 0) |
| `rx_frames` | u32 |
| `lost_frames` | u32 |
| `loss_x100` | u16 (% × 100) |
| `rate_fps` | u8 (frames/s no último segundo) |

### Comandos de sessão

Requisição: `u8 opcode` + parâmetros. Resultado: 0 OK, 1 não suportado, 2 parâmetro inválido,
3 estado inválido.

| Opcode | Parâmetros | Ação |
|---|---|---|
| `0x01` START_SESSION | `u16 participant_id, u8 series_total` | inicia sessão em REPOUSO |
| `0x02` NEXT_STAGE | — | avança para a próxima etapa |
| `0x03` SET_RPE | `u8 value` | registra RPE na etapa atual |
| `0x04` STOP_SESSION | — | encerra (FIM) |

## 3. Controlador → dashboard web (WebSocket, JSON)

O controlador publica em `ws://127.0.0.1:8765` mensagens
`{"type": "features"|"waveform"|"session"|"link"|"controller"|"response", ...}` com os campos acima
em unidades físicas (`hr_bpm`, `emg_rms_mv` etc.). A mensagem `controller` traz o estado BLE de
cada nó e a gravação:

```json
{"type": "controller", "recording": "data/20261211-170333_p003_s1",
 "nodes": [{"node_id": 1, "name": "pulso", "ble": "connected", "address": "AA:BB:CC:DD:EE:01",
            "rssi": -58, "mtu": 247, "firmware": "0.7.0", "protocol_version": 2,
            "signals": ["ppg", "imu"], "sample_rates_hz": {"ppg": 100, "imu": 50},
            "streaming": false, "last_frame_age_ms": 0, "loss_pct": 0, "rejected": 0}, ...]}
```

`ble` é `searching`, `connecting` ou `connected`; `rssi` é o do anúncio, medido ao conectar.

A dashboard envia `{"cmd": "start", "participant_id": 3, "series_total": 3}`, `{"cmd": "next"}`,
`{"cmd": "rpe", "value": 13}` e `{"cmd": "stop"}`; a resposta é
`{"type": "response", "opcode": 1, "result": "ok"}`.
