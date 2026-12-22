# Rebuild and serve the browser emulator on Windows. See README.md for setup.
[CmdletBinding()]
param(
    [ValidateRange(1, 65535)][int]$Port = 8000,
    [switch]$NoBrowser
)

$ErrorActionPreference = 'Stop'
$output = Join-Path $PSScriptRoot 'app\build\emu'

$baseDir = $env:FM1_BASE
if (!$baseDir) {
    $baseDir = Join-Path $PSScriptRoot 'base'
    if (!(Test-Path -LiteralPath "$baseDir\tools\build.py" -PathType Leaf)) {
        $baseDir = Join-Path $PSScriptRoot 'app\build\local-src\base'
    }
}
$builder = Join-Path $baseDir 'tools\build.py'
if (!(Test-Path -LiteralPath $builder -PathType Leaf)) {
    throw "Cannot find fm1-base tools\build.py. Follow the README submodule setup or set FM1_BASE to a prepared fm1-base directory."
}

$emcc = Get-Command emcc.exe -CommandType Application -ErrorAction SilentlyContinue
if ($env:EMSDK) {
    $emscripten = Join-Path $env:EMSDK 'upstream\emscripten'
} elseif ($emcc) {
    $emscripten = Split-Path -Parent $emcc.Source
} else {
    $emscripten = Join-Path $PSScriptRoot 'build\emsdk\upstream\emscripten'
}
if (!(Test-Path -LiteralPath "$emscripten\emcc.exe" -PathType Leaf)) {
    throw "Cannot find emcc.exe in $emscripten. Activate Emscripten or set EMSDK to the SDK root."
}

function Find-EmulatorPython {
    if ($env:FM1_PYTHON) {
        $candidates = @($env:FM1_PYTHON)
    } else {
        $candidates = @(
            Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
            # Skip the Microsoft Store redirectors when probing PATH.
            Get-Command python.exe, python3.exe -All -CommandType Application -ErrorAction SilentlyContinue |
                Where-Object { $_.Source -notlike '*\Microsoft\WindowsApps\*' } |
                Select-Object -ExpandProperty Source
            Join-Path $env:USERPROFILE 'miniconda3\python.exe'
        )
        $launcher = Get-Command py.exe -CommandType Application -ErrorAction SilentlyContinue
        if ($launcher) {
            $candidates += $launcher.Source
        }
    }
    # gen_font.py uses OpenType features, which require Pillow's RAQM support.
    $probe = @"
import sys
try:
    from PIL import features
except ImportError:
    sys.exit(1)
sys.exit(0 if sys.version_info.major == 3 and features.check('raqm') else 1)
"@
    foreach ($candidate in $candidates) {
        if (!(Test-Path -LiteralPath $candidate -PathType Leaf)) { continue }
        & $candidate -c $probe
        if ($LASTEXITCODE -eq 0) { return $candidate }
    }
    throw "Python 3 with Pillow and RAQM is required. Set FM1_PYTHON to python.exe and, if necessary, FM1_FONT_LIBS to the folder containing libfribidi-0.dll."
}

$oldPath = $env:Path
$oldPython = $env:EMSDK_PYTHON
$oldUtf8 = $env:PYTHONUTF8
try {
    $env:Path = "$emscripten;$oldPath"
    if ($env:FM1_FONT_LIBS) {
        if (!(Test-Path -LiteralPath $env:FM1_FONT_LIBS -PathType Container)) {
            throw "FM1_FONT_LIBS directory not found: $env:FM1_FONT_LIBS"
        }
        $env:Path = "$env:FM1_FONT_LIBS;$env:Path"
    } else {
        $gimpBin = Join-Path $env:LOCALAPPDATA 'Programs\GIMP 3\bin'
        if (Test-Path -LiteralPath "$gimpBin\libfribidi-0.dll") {
            $env:Path += ";$gimpBin"
        }
    }
    $env:PYTHONUTF8 = '1'
    $python = Find-EmulatorPython
    if (!$env:EMSDK_PYTHON) { $env:EMSDK_PYTHON = $python }
    Write-Verbose "Using $python, $builder and $emscripten"
    & $python $builder (Join-Path $PSScriptRoot 'app') --web
    if ($LASTEXITCODE -ne 0) { throw "Emulator build failed (exit $LASTEXITCODE)." }
} finally {
    $env:Path = $oldPath
    $env:EMSDK_PYTHON = $oldPython
    $env:PYTHONUTF8 = $oldUtf8
}

# Serve in this console so Ctrl+C or closing the terminal ends the listener.
$serve = @"
import ctypes
import functools
import http.server
import signal
import socket
import sys
import webbrowser

port = int(sys.argv[1])

# A launcher can inherit Windows' ignore-Ctrl+C flag from its terminal host.
ctypes.windll.kernel32.SetConsoleCtrlHandler(None, False)
signal.signal(signal.SIGINT, signal.default_int_handler)
handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=sys.argv[2])
class EmulatorServer(http.server.ThreadingHTTPServer):
    allow_reuse_address = False

    def server_bind(self):
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()

try:
    try:
        server = EmulatorServer(('127.0.0.1', port), handler)
    except OSError as error:
        if error.winerror not in (10048, 10013):
            raise
        print(f'Port {port} is unavailable. Using a free port for this session.')
        server = EmulatorServer(('127.0.0.1', 0), handler)
except OSError as error:
    sys.exit(f'Could not start the emulator on port {port}: {error}. Try -Port 8001.')

with server:
    url = f'http://127.0.0.1:{server.server_port}/'
    print(f'Emulator ready at {url}  Press Ctrl+C or close this terminal to stop.', flush=True)
    try:
        if sys.argv[3] == 'open':
            webbrowser.open(url)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
"@
$browser = if ($NoBrowser) { 'skip' } else { 'open' }
& $python -c $serve $Port $output $browser
if ($LASTEXITCODE -ne 0) { throw "Emulator server exited with code $LASTEXITCODE." }
