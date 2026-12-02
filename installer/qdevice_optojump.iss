#define MyAppName "QDevice Microgate OptoJump Next for QTM"
#define MyAppVersion "1.0.0"
#define MyAppPublisher "Technosport"
#define MyAppURL "https://github.com/Technosport/QDevice-Microgate-Optojump"

[Setup]
AppId={{C9F3E7A2-4B18-4D92-A6C1-3E8B5F0D2010}
AppName={#MyAppName}
AppVersion={#MyAppVersion}
AppPublisher={#MyAppPublisher}
AppPublisherURL={#MyAppURL}
AppSupportURL={#MyAppURL}
AppUpdatesURL={#MyAppURL}
DefaultDirName={autopf64}\Qualisys\Qualisys Track Manager\Input_Devices
DisableDirPage=no
DirExistsWarning=no
DisableProgramGroupPage=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
PrivilegesRequired=admin
OutputDir=..\dist
OutputBaseFilename=QDevice-Microgate-Optojump-Setup-v{#MyAppVersion}
Compression=lzma2
SolidCompression=yes
WizardStyle=modern
LicenseFile=..\LICENSE

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"
Name: "french"; MessagesFile: "compiler:Languages\French.isl"

[Files]
Source: "..\build\Release\qdevice_optojump.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\assets\qdevice_optojump.png"; DestDir: "{app}"; Flags: ignoreversion
