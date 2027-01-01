@echo off
cd /d F:\RM
git add .
git commit -m "auto sync %date% %time%"
git push
pause