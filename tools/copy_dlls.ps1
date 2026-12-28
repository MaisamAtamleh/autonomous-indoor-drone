# copy_dlls.ps1 - after building from source (INSTALL.md part B): puts every DLL the exe needs
# next to it, so the program runs on this computer WITHOUT changing PATH.
#
#   powershell -ExecutionPolicy Bypass -File tools\copy_dlls.ps1 `
#       -OpenCV "C:\opencv\build" -Pangolin "C:\Pangolin\build" -Glew "C:\glew\glew-2.1.0" -Vcpkg "C:\vcpkg"
#
# Any argument you leave out is skipped. Boost and OpenSSL DLLs are copied by vcpkg itself
# during the build (VCPKG_APPLOCAL_DEPS); -Vcpkg copies them again in case they are missing.
param(
    [string]$OpenCV = "",
    [string]$Pangolin = "",
    [string]$Glew = "",
    [string]$Vcpkg = ""
)
$root = Split-Path -Parent $PSScriptRoot
$rel = Join-Path $root "ORB_SLAM3\build_vs2022\Release"
if (-not (Test-Path (Join-Path $rel "mono_realtime_localization.exe"))) {
    Write-Host "*** $rel\mono_realtime_localization.exe not found - build first (INSTALL.md part B)"; exit 1
}
function CopyFrom($dir, $patterns) {
    if ($dir -eq "") { return }
    if (-not (Test-Path $dir)) { Write-Host "*** not found: $dir"; return }
    foreach ($p in $patterns) {
        Get-ChildItem -Path $dir -Recurse -Filter $p -ErrorAction SilentlyContinue |
            Where-Object { $_.FullName -notmatch "\\debug\\|\\Debug\\" } |
            ForEach-Object { Copy-Item $_.FullName $rel -Force; Write-Host "  copied $($_.Name)" }
    }
}
CopyFrom $OpenCV   @("opencv_world4???.dll", "opencv_videoio_ffmpeg4*_64.dll")
CopyFrom $Pangolin @("pango_*.dll", "tinyobj.dll")
CopyFrom $Glew     @("glew32.dll")
if ($Vcpkg -ne "") {
    CopyFrom (Join-Path $Vcpkg "installed\x64-windows\bin") @("boost_serialization-*.dll", "libcrypto-3-x64.dll")
}
Write-Host "`nDone. Run 0_check_setup.bat to check."
