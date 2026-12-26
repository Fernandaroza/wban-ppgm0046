@echo off
cd /d "%~dp0"
echo Painel com sinais SIMULADOS (nao precisa de sensores nem de Bluetooth).
echo Abra no navegador o endereco mostrado abaixo. Para encerrar: Ctrl+C.
py -3.12 dashboard.py --simular
pause
