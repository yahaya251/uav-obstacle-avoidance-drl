# Reuse a matching installation without changing the desktop or copying another bundle.
# The list is derived from the exact tar arguments used by a fresh installation.
function Get-ViewerManifest([string[]]$Arguments){
    $records=[ordered]@{}
    $folder=''
    for($i=2;$i -lt $Arguments.Count;$i++){
        if($Arguments[$i] -ceq '-C'){
            $i++
            $folder=$Arguments[$i]
            continue
        }
        $name=$Arguments[$i]
        if($name -cnotmatch '^[A-Za-z0-9_-]+(?:/[A-Za-z0-9_-]+)*[.][A-Za-z0-9.]+$' -or $records.Contains($name)){throw 'Invalid viewer resource name.'}
        $file=Join-Path $folder $name
        if($name.EndsWith('.sh')){
            $normalized=[IO.File]::ReadAllText($file).Replace("`r`n","`n")
            $hash=[Convert]::ToHexString([Security.Cryptography.SHA256]::HashData([Text.Encoding]::UTF8.GetBytes($normalized)))
        }else{$hash=(Get-FileHash -Algorithm SHA256 -LiteralPath $file).Hash}
        $records[$name]=$hash.ToLowerInvariant()
    }
    foreach($name in 'pairs.json','screen.py','arena.py'){$records["Display/$name"]=$records[$name]}
    foreach($name in 'arena.py','contact_check.py','layouts.json','frozen.py','actor.json','actor_v2.json','winner.json'){$records["Sim/$name"]=$records[$name]}
    $records["Tools/escape_protocol.py"]=$records["escape_protocol.py"]
    foreach($key in $records.Keys){if(!$records[$key]){throw "Missing hash for $key"}; "$($records[$key])  $key"}
}
function Test-ViewerReuse([string[]]$Arguments,[string]$Config,[string]$LogDir){
    $inputLines=@(Get-ViewerManifest -Arguments $Arguments)
    $inputLines | Set-Content -LiteralPath (Join-Path $LogDir 'expected.sha256') -Encoding ascii
    $remote=@'
set -e
target=$(readlink -f "$HOME/uav-nav-runtime/flight-current") || exit 17
case "$target" in "$HOME"/uav-nav-runtime/fst/gui-*) ;; *) exit 17;; esac
cd "$target" || exit 17
tr -d '\r' | sha256sum --check --status - || exit 17
test "$(readlink -f CrossSim/Policy)" = "$target/Sim" || exit 17
desk=$(xdg-user-dir DESKTOP)
for n in 00 01 02 03 04 05 06 07 08 09 10;do
 f="$desk/wia-final-$n.desktop"
 test -x "$f" && grep -qx 'X-WIA-Final=true' "$f" || exit 17
done
echo "Matching deployment $target"
bash Desktop/session.sh check
bash Desktop/session.sh replay
'@
    $lines=@($inputLines | & ssh.exe -F $Config wia3002-ubuntu $remote.Replace("`r","") 2>&1 | Tee-Object -FilePath (Join-Path $LogDir 'reuse.log'))
    $exitCode=$LASTEXITCODE
    foreach($line in $lines){Write-Host $line}
    if($exitCode -eq 17){return $false}
    if($exitCode){throw "The guest could not verify its viewer. See $LogDir."}
    $match=@($lines | Where-Object {$_ -cmatch '^Matching deployment /home/uav/uav-nav-runtime/fst/gui-[0-9]+-[a-f0-9]+$'})
    if($match.Count -ne 1){throw 'Could not identify a verified guest viewer.'}
    $path=$match[0].Substring('Matching deployment /home/uav/'.Length)
    Set-Content -LiteralPath (Join-Path $LogDir 'guest-id.txt') -Value $path -Encoding ascii
    Write-Host "Reused $($inputLines.Count) verified project resources and the installed desktop actions."
    return $true
}
