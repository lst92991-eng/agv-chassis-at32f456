$ErrorActionPreference = 'Stop'
$releaseUrl = 'https://github.com/lst92991-eng/agv-chassis-at32f456/releases/download/windows-canfd-loopback-v1/CANFD-loopback-win64.zip'
$expectedHash = '2B5AA29FC3663FE43C598C86A5B924DB1C11FBBA872617DDFCC0065612ECA322'
$destination = [IO.Path]::GetFullPath($env:AGV_CANFD_LOOPBACK_DIR)
$cache = [IO.Path]::GetDirectoryName($destination)
$launcher = Join-Path $destination 'run-loopback.cmd'
if (Test-Path -LiteralPath $launcher -PathType Leaf) { return }

New-Item -ItemType Directory -Path $cache -Force | Out-Null
$stage = Join-Path $cache ('download-' + [Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $stage | Out-Null
try {
    $archive = Join-Path $stage 'CANFD-loopback-win64.zip'
    Write-Host 'Downloading the Windows x64 CAN FD loopback package...'
    & curl.exe --fail --location --silent --show-error --retry 2 --output $archive $releaseUrl
    if ($LASTEXITCODE -ne 0) { throw "Download failed (curl exit code $LASTEXITCODE)." }
    if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash -ne $expectedHash) {
        throw 'The downloaded package failed SHA-256 verification.'
    }

    $payload = Join-Path $stage 'payload'
    Expand-Archive -LiteralPath $archive -DestinationPath $payload
    foreach ($file in 'run-loopback.cmd', 'runtime\python.exe', 'canfd-test.py') {
        if (-not (Test-Path -LiteralPath (Join-Path $payload $file) -PathType Leaf)) {
            throw "The package is missing $file."
        }
    }
    try {
        [IO.Directory]::Move($payload, $destination)
    } catch [IO.IOException] {
        if (-not (Test-Path -LiteralPath $launcher -PathType Leaf)) { throw }
    }
} finally {
    $resolvedStage = (Resolve-Path -LiteralPath $stage).ProviderPath
    if ([IO.Path]::GetDirectoryName($resolvedStage) -eq $cache) {
        Remove-Item -LiteralPath $resolvedStage -Recurse -Force -ErrorAction SilentlyContinue
    }
}
