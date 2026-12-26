# WBAN para observar fadiga muscular (ESP32 + BLE)

PPGM0046 · Tópicos Especiais em Mecatrônica II · PPGM/UFBA

Protótipo de rede corporal sem fio com dois nós ESP32 (pulso: MAX30102 + MPU-6050; braço: Muscle Sensor v3 + MPU-6050), coordenador em Python e painel ao vivo.

**Comece pelo relatório:** [`01_Relatorio/Relatorio_WBAN_PPGM0046.pdf`](01_Relatorio/Relatorio_WBAN_PPGM0046.pdf). A seção "Guia de Reprodução" traz o passo a passo completo.

## Pastas

| Pasta | Conteúdo |
|---|---|
| [01_Relatorio](01_Relatorio) | Relatório em PDF e código-fonte LaTeX |
| [02_Software_para_instalar](02_Software_para_instalar) | Links oficiais dos programas |
| [03_Codigos](03_Codigos) | Firmware, painel Python, scripts `.bat` |
| [04_Esquemas_e_Ligacoes](04_Esquemas_e_Ligacoes) | Esquemas e medição |
| [05_Fotos](05_Fotos) | Fotos F01 a F09 e capturas de tela |
| [06_Videos](06_Videos) | Vídeos V01 a V05 |
| [07_Material_da_disciplina](07_Material_da_disciplina) | Material de apoio |

## Fotos

| # | Foto | Descrição |
|---|---|---|
| F01 | [<img src="05_Fotos/F01_Bancada_geral_com_notebook.jpg" width="140">](05_Fotos/F01_Bancada_geral_com_notebook.jpg) | **Bancada geral com o notebook.** Visão geral da bancada de teste: os dois circuitos montados em protoboards, o notebook que roda o painel, o oxímetro de dedo comercial, cabos USB e uma bateria LiPo. |
| F02 | [<img src="05_Fotos/F02_Punho_com_sensor_de_pulso_e_bancada.jpg" width="140">](05_Fotos/F02_Punho_com_sensor_de_pulso_e_bancada.jpg) | **Punho com o sensor de pulso fixado e a bancada.** Punho do participante com o sensor de pulso MAX30102 preso por fita transparente (o lado do sensor óptico fica voltado para a pele), cabo flat colorido seguindo para a protoboard do nó 1, e uma fita azul usada como marca no punho. |
| F03 | [<img src="05_Fotos/F03_No_do_pulso_sensor_no_punho.jpg" width="140">](05_Fotos/F03_No_do_pulso_sensor_no_punho.jpg) | **Nó do pulso: sensor no punho e oxímetro de referência.** Nó 1 (pulso): MAX30102 colado ao dorso do punho com fita, cabo flat colorido até a protoboard do nó, e oxímetro de dedo comercial usado como referência de comparação da frequência de pulso. |
| F04 | [<img src="05_Fotos/F04_Braco_instrumentado_e_circuitos.jpg" width="140">](05_Fotos/F04_Braco_instrumentado_e_circuitos.jpg) | **Braço instrumentado e os dois circuitos.** Participante com os eletrodos no bíceps (vermelho e verde) e o sensor de pulso no punho; sobre a mesa, os circuitos dos dois nós, o hub USB, duas baterias LiPo e jumpers. |
| F05 | [<img src="05_Fotos/F05_Braco_com_eletrodos_e_bancada.jpg" width="140">](05_Fotos/F05_Braco_com_eletrodos_e_bancada.jpg) | **Braço com eletrodos e bancada.** Outro ângulo do braço com os eletrodos vermelho e verde, o oxímetro de dedo, o hub USB e as protoboards; uma bateria LiPo em primeiro plano. |
| F06 | [<img src="05_Fotos/F06_Eletrodos_MID_e_END_no_biceps.jpg" width="140">](05_Fotos/F06_Eletrodos_MID_e_END_no_biceps.jpg) | **Eletrodos no ventre do bíceps (detalhe).** Detalhe dos dois eletrodos descartáveis no bíceps: o vermelho no meio do ventre muscular (MID) e o verde alinhado a ele, mais próximo do tendão (END), com os fios presos ao braço. |
| F07 | [<img src="05_Fotos/F07_Eletrodo_de_referencia_no_cotovelo.jpg" width="140">](05_Fotos/F07_Eletrodo_de_referencia_no_cotovelo.jpg) | **Eletrodo de referência no cotovelo.** Eletrodo com garra amarela fixado com fita sobre o cotovelo, região óssea sem músculo, usado como referência elétrica (REF). |
| F08 | [<img src="05_Fotos/F08_Teste_em_andamento.jpg" width="140">](05_Fotos/F08_Teste_em_andamento.jpg) | **Teste em andamento.** Participante sentado com os eletrodos no bíceps e o sensor de pulso no punho, durante um teste; a mão está junto ao circuito do nó 1, com um LED vermelho aceso em uma das placas, baterias LiPo e jumpers sobre a mesa. |
| F09 | [<img src="05_Fotos/F09_Braco_e_dobra_do_cotovelo_sem_eletrodos.jpg" width="140">](05_Fotos/F09_Braco_e_dobra_do_cotovelo_sem_eletrodos.jpg) | **Braço e dobra do cotovelo, sem eletrodos.** Braço do participante visto de perto, sem eletrodos, mostrando a região do cotovelo onde o eletrodo de referência é fixado (veja F07). |

## Vídeos (clique na miniatura para abrir o arquivo)

| # | Miniatura | Descrição |
|---|---|---|
| V01 | [<img src="06_Videos/miniaturas/V01.jpg" width="200">](06_Videos/V01_Colocacao_dos_eletrodos_no_biceps.mp4) | **Colocação dos eletrodos no bíceps.** Passo a passo da fixação dos eletrodos descartáveis no braço: primeiro o eletrodo vermelho, depois o verde ao lado, e a conferência da posição; ao final, o circuito na mesa. |
| V02 | [<img src="06_Videos/miniaturas/V02.jpg" width="200">](06_Videos/V02_PPG_do_pulso_e_oximetro_de_dedo.mp4) | **Frequência de pulso no painel e oxímetro de dedo.** O painel do notebook mostra a frequência de pulso medida pelo nó do pulso enquanto o oxímetro de dedo comercial mostra a sua leitura; a câmera percorre o punho com o sensor de pulso, os dois circuitos e as baterias. |
| V03 | [<img src="06_Videos/miniaturas/V03.jpg" width="200">](06_Videos/V03_Painel_ao_vivo_contracoes_e_multimetro.mp4) | **Painel ao vivo: contrações leves e fortes, e multímetro.** Sessão com o painel ao vivo: o estado do braço passa por repouso, contração leve e contração forte, com porcentagem da força máxima, número de repetições, indicativo de fadiga e gráfico do sEMG; o vídeo também mostra o participante contraindo o braço com os eletrodos e as ponteiras do multímetro sobre a mesa. |
| V04 | [<img src="06_Videos/miniaturas/V04.jpg" width="200">](06_Videos/V04_Painel_fadiga_moderada_e_repeticoes.mp4) | **Painel em outro notebook: repetições e fadiga moderada.** O painel aberto no navegador de outro notebook (MacBook), acessado pela rede local: o texto passa de 'Músculo em repouso' para 'Contraindo (forte)' com 100% da força máxima, 7 repetições e fadiga indicativa 'moderada'. |
| V05 | [<img src="06_Videos/miniaturas/V05.jpg" width="200">](06_Videos/V05_Monitor_Streamlit_do_grupo.mp4) | **Monitor BLE feito pelo grupo (firmware de 17 a 19/12).** Gravação de tela do monitor 'WBAN BLE Monitor' (Streamlit) usado nos primeiros testes: conexão ao nó 1, contador de pacotes recebidos crescendo e estimativas de frequência cardíaca e SpO2 (estimativas, sem uso clínico). |

## Como baixar tudo

Botão verde **Code** → **Download ZIP**, ou `git clone` do endereço do repositório. Descompacte em uma pasta curta e sem acentos, por exemplo `C:\WBAN`.
