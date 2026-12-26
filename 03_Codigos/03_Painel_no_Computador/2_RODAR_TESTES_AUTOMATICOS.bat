@echo off
cd /d "%~dp0"
py -3.12 -m unittest test_wban_packet -v
echo.
echo O esperado e: Ran 6 tests ... OK
pause
