param([int]$trials,[string]$pyScript)

$username = ([Environment]::UserName)
$env:SOFA_ROOT = "C:\Users\$username\Softs\SOFA\build"

$env:PATH += ";$env:SOFA_ROOT\bin\"
$env:PYTHONPATH += ";$env:SOFA_ROOT\lib\python3\site-packages\"
$env:PYTHONPATH +=";C:\Users\$username\Softs\SOFA\plugins\STLIB\python3\src"

python ./optimize.py -n $trials $pyScript