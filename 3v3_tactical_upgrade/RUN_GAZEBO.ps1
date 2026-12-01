param([ValidateSet(1,3)][int]$Size=3,[ValidateSet('JES','MARL')][string]$Red='JES',[ValidateSet('JES','MARL')][string]$Blue='MARL',[string]$Distribution='Ubuntu-24.04')
$ErrorActionPreference='Stop'
$taskRoot=$PSScriptRoot.Replace('\','/')
if($taskRoot -notmatch '^([A-Za-z]):/(.*)$'){throw 'Place this project on a local Windows drive.'}
$wslRoot='/mnt/'+$Matches[1].ToLower()+'/'+$Matches[2]
& wsl.exe -d $Distribution -- bash "$wslRoot/gazebo/launch/run_3v3.sh" "$Size" "$Red" "$Blue"
if($LASTEXITCODE -ne 0){throw "Gazebo launch failed ($LASTEXITCODE). Check the selected WSL distro and installed Jazzy/Gazebo dependencies."}
