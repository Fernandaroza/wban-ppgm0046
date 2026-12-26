@echo off
cd /d "%~dp0"
echo Instalando as bibliotecas Python (bleak, matplotlib, pandas)...
py -3.12 -m pip install -r requirements.txt
echo.
echo Se nao apareceu nenhuma mensagem de erro em vermelho, a instalacao terminou.
pause
