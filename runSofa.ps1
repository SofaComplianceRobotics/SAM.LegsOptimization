param([string]$pyScript)

$username = ([Environment]::UserName)
$SOFA_ROOT = "C:\Users\$username\Softs\SOFA"

$env:PATH += ";$SOFA_ROOT\build\bin\Release\"
$env:PYTHONPATH += ";$SOFA_ROOT\plugins\STLIB\python3\src"
$env:PATH += ";C:\Users\$username\AppData\Local\Programs\Python\Python310\"

runSofa.exe -l SofaPython3,SofaImGui -g imgui $pyScript