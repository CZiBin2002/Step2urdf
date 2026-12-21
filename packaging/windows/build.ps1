# Run from PowerShell 7 on Windows x64. Source may be a WSL UNC path.
param([ValidatePattern('^[0-9]+\.[0-9]+\.[0-9]+$')][string]$Version,
      [string]$Source = (Get-Item "$PSScriptRoot\..\..").FullName,
      [string]$Stage = (Join-Path $env:TEMP ("step2urdf-build-" + [guid]::NewGuid().ToString("N"))))
$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$Engine = "$Stage\engine"
$Runtime = "$Engine\runtime"
$Output = "$Source\release"
New-Item -ItemType Directory -Force -Path $Stage, "$Stage\bin", "$Engine\skill", "$Engine\mcp", $Output | Out-Null
Push-Location $Stage
try {
    if (!(Test-Path "$Runtime\python.exe")) {
        curl.exe -fsSL --retry 3 https://www.python.org/ftp/python/3.13.12/python-3.13.12-embed-amd64.zip -o embedded.zip
        if ((Get-FileHash embedded.zip).Hash -ne "76F238F606250C87C6BEAC75DCCD35EE99070A13490555936ABB6CB64ECCE3D0") {
            throw "Unexpected CPython archive checksum"
        }
        Expand-Archive embedded.zip -DestinationPath $Runtime
        Set-Content "$Runtime\python313._pth" -Encoding ascii -Value "python313.zip",".","..","Lib\site-packages","import site"
    }
    $lock = "$PSScriptRoot\requirements.lock"
    $hash = (Get-FileHash $lock).Hash
    if (!(Test-Path "runtime-$hash.ok")) {
        python -m pip install --no-deps -t build-pip pip==25.3 --disable-pip-version-check
        & "$Runtime\python.exe" -c "import sys; sys.path.insert(0,'build-pip'); import pip; sys.exit(pip.main())" install --disable-pip-version-check --only-binary=:all: --no-compile --no-warn-script-location --require-hashes --upgrade -t "$Runtime\Lib\site-packages" -r "$lock"
        New-Item "runtime-$hash.ok" -ItemType File | Out-Null
    }
    $vs = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    $crt = Get-ChildItem "$vs\VC\Redist\MSVC\*\x64\Microsoft.VC*.CRT" -Directory | Sort-Object FullName -Descending | Select-Object -First 1
    if (!$crt) { throw "Install Visual Studio x64 C++ redistributable files" }
    Copy-Item "$($crt.FullName)\msvcp*.dll", "$($crt.FullName)\concrt*.dll" -Destination $Runtime -Force
    Copy-Item "$Source\package*.json", "$Source\index.html", "$Source\vite.config.js", "$Source\frontend" -Destination $Stage -Force -Recurse
    New-Item -ItemType Directory -Force -Path "$Stage\src-tauri" | Out-Null
    Copy-Item "$Source\src-tauri\*" -Destination "$Stage\src-tauri" -Force -Recurse -Exclude target,gen
    if ($Version) {
        $config = Get-Content src-tauri\tauri.conf.json -Raw | ConvertFrom-Json
        $config.version = $Version
        $config | ConvertTo-Json -Depth 16 | Set-Content src-tauri\tauri.conf.json -Encoding utf8NoBOM
    }
    Copy-Item "$Source\workbench", "$Source\step2urdf", "$Source\LICENSE", "$PSScriptRoot\path_entry.py" -Destination $Engine -Recurse -Force -Exclude __pycache__
    Copy-Item "$Source\examples" -Destination $Engine -Recurse -Force
    Copy-Item "$Source\mcp\server.py" -Destination "$Engine\mcp" -Force
    Copy-Item "$Source\.cursor\skills\step2urdf-upload" -Destination "$Engine\skill" -Recurse -Force -Exclude __pycache__
    npm.cmd ci --include=dev --no-fund --no-audit
    npm.cmd run build
    Copy-Item dist -Recurse -Destination $Engine -Force
    rustc --edition=2021 -O src-tauri\cli.rs -o bin\step2urdf.exe
    & .\bin\step2urdf.exe -b :demo: validate --format urdf mjcf usd
    & .\node_modules\.bin\tauri.cmd build --bundles nsis -- --locked
    $file = Get-ChildItem "src-tauri\target\release\bundle\nsis\*-setup.exe" | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (!$file) { throw 'NSIS did not produce an installer' }
    Copy-Item $file.FullName -Destination $Output -Force
    $checksum = Get-FileHash "$Output\$($file.Name)"
    "$($checksum.Hash.ToLowerInvariant())  $($file.Name)" | Set-Content "$Output\$($file.Name).sha256" -Encoding ascii
    $checksum
} finally {
    Pop-Location
}
