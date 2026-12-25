; Installer for Windows, built with Inno Setup 6:
;   iscc /DAppVersion=0.5.0 /DExe=..\..\dist\kutta3d.exe packaging\windows\kutta3d.iss
; Installs for the current user, so no administrator rights are needed.
#ifndef AppVersion
  #define AppVersion "0.5.0"
#endif
#ifndef Exe
  #define Exe "..\..\dist\kutta3d.exe"
#endif

[Setup]
AppId={{7B0E4B0C-6C1D-4E0B-9E0B-3D9B6A2F5C31}
AppName=Kutta 3D
AppVersion={#AppVersion}
AppPublisher=Kutta 3D
DefaultDirName={autopf}\Kutta 3D
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
SetupIconFile=..\icon\kutta3d.ico
OutputDir=..\..\dist
OutputBaseFilename=kutta3d-{#AppVersion}-windows-x64-setup
UninstallDisplayIcon={app}\kutta3d.exe
ChangesAssociations=yes
CloseApplications=yes

[Languages]
Name: "tr"; MessagesFile: "compiler:Languages\Turkish.isl"
Name: "en"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; Flags: unchecked
Name: "k3d"; Description: "{cm:AssocFileExtension,Kutta 3D,.k3d}"

[Files]
Source: "{#Exe}"; DestDir: "{app}"; DestName: "kutta3d.exe"; Flags: ignoreversion
Source: "..\..\README.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\README.tr.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\LICENSE*"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\Kutta 3D"; Filename: "{app}\kutta3d.exe"
Name: "{autodesktop}\Kutta 3D"; Filename: "{app}\kutta3d.exe"; Tasks: desktopicon

[Registry]
Root: HKA; Subkey: "Software\Classes\.k3d"; ValueType: string; ValueData: "Kutta3D.Scene"; Flags: uninsdeletevalue; Tasks: k3d
Root: HKA; Subkey: "Software\Classes\Kutta3D.Scene"; ValueType: string; ValueData: "Kutta 3D"; Flags: uninsdeletekey; Tasks: k3d
Root: HKA; Subkey: "Software\Classes\Kutta3D.Scene\shell\open\command"; ValueType: string; ValueData: """{app}\kutta3d.exe"" --scene ""%1"""; Tasks: k3d

[Run]
Filename: "{app}\kutta3d.exe"; Description: "{cm:LaunchProgram,Kutta 3D}"; Flags: nowait postinstall skipifsilent
