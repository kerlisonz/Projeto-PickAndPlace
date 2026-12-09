# Script PowerShell para compilar (se necessário) e subir a demo no Windows (ROS 2 nativo)
# Uso (dentro de um terminal já com o ambiente ROS 2 carregado):
#   .\scripts\rodar_demo.ps1
#   .\scripts\rodar_demo.ps1 -Rebuild
#   .\scripts\rodar_demo.ps1 -NoLoop

param(
    [switch]$Rebuild,
    [switch]$NoLoop,
    [switch]$NoRviz
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$WsDir = Join-Path $RepoRoot "ros2_ws"
$SetupScript = Join-Path $WsDir "install\setup.ps1"

if (-not (Get-Command ros2 -ErrorAction SilentlyContinue)) {
    Write-Host "ERRO: comando 'ros2' não encontrado no PATH." -ForegroundColor Red
    Write-Host "Carregue primeiro o ambiente do ROS 2 (ex.: C:\dev\ros2_humble\local_setup.ps1 ou pixi shell)." -ForegroundColor Yellow
    exit 1
}

if ($Rebuild -or -not (Test-Path $SetupScript)) {
    Write-Host ">> Compilando workspace ROS 2 em $WsDir ..." -ForegroundColor Cyan
    Push-Location $WsDir
    try {
        colcon build --packages-select pick_place_demo
    } finally {
        Pop-Location
    }
}

. $SetupScript

$LaunchArgs = @()
if ($NoLoop) { $LaunchArgs += "auto_loop:=false" }
if ($NoRviz) { $LaunchArgs += "use_rviz:=false" }

Write-Host ">> Iniciando demo Pick-and-Place (ROS 2 + RViz2) ..." -ForegroundColor Green
ros2 launch pick_place_demo pick_place.launch.py @LaunchArgs
