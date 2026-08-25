$ErrorActionPreference = 'Stop'
$env:PYTHONPATH = Join-Path $PSScriptRoot '..\src'
python -m pytest
python -m oomwoo_adaptive_clean.benchmark

