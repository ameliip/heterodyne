; Inno Setup script for the per-user Windows installer of Heterodyne.
;
; Build from the repository root with:
;   ISCC packaging\windows\heterodyne.iss
; Optional preprocessor defines:
;   /DAppVersion=0.5.0  override the version read from Cargo.toml
;   /DSourceDir=...     directory containing heterodyne-app.exe and heterodyne.exe
;   /DOutputDir=...     directory for Heterodyne-Setup-vX.Y.Z-x64.exe

#ifndef AppVersion
  #define AppVersion RemoveQuotes(ReadIni(AddBackslash(SourcePath) + "..\..\Cargo.toml", "workspace.package", "version", "0.0.0"))
#endif
#ifndef SourceDir
  #define SourceDir AddBackslash(SourcePath) + "..\..\target\release"
#endif
#ifndef OutputDir
  #define OutputDir AddBackslash(SourcePath) + "..\..\dist"
#endif

[Setup]
; A stable AppId keeps the same installation when a newer version is installed in place.
AppId={{B5D2C9B3-8C6E-4F9A-9A3A-6B3F7D2E4C11}
AppName=Heterodyne
AppVersion={#AppVersion}
AppVerName=Heterodyne {#AppVersion}
AppPublisher=ameliip
AppPublisherURL=https://github.com/ameliip/heterodyne
AppSupportURL=https://github.com/ameliip/heterodyne
AppUpdatesURL=https://github.com/ameliip/heterodyne/releases
VersionInfoVersion={#AppVersion}.0
VersionInfoDescription=Heterodyne SDR receiver
DefaultDirName={localappdata}\Programs\Heterodyne
DefaultGroupName=Heterodyne
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
OutputDir={#OutputDir}
OutputBaseFilename=Heterodyne-Setup-v{#AppVersion}-x64
SetupIconFile=..\..\crates\app\assets\icon.ico
UninstallDisplayName=Heterodyne
UninstallDisplayIcon={app}\heterodyne-app.exe
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
AllowNoIcons=yes
CloseApplications=yes
RestartApplications=no
SetupLogging=yes

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Files]
Source: "{#SourceDir}\heterodyne-app.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#SourceDir}\heterodyne.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\LICENSE"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\README.md"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\Heterodyne"; Filename: "{app}\heterodyne-app.exe"; WorkingDir: "{app}"; Comment: "Heterodyne SDR receiver"
Name: "{autodesktop}\Heterodyne"; Filename: "{app}\heterodyne-app.exe"; WorkingDir: "{app}"; Tasks: desktopicon

[Run]
Filename: "{app}\heterodyne-app.exe"; Description: "{cm:LaunchProgram,Heterodyne}"; Flags: nowait postinstall skipifsilent
