-- include subprojects
local local_cl = path.join(os.scriptdir(), "lib", "commonlibsse-ng")
local shared_cl = path.join(os.scriptdir(), "..", "..", "HairHelmetFix", "lib", "commonlibsse-ng")
if os.isfile(path.join(local_cl, "xmake.lua")) then
    includes("lib/commonlibsse-ng")
elseif os.isfile(path.join(shared_cl, "xmake.lua")) then
    includes("../../HairHelmetFix/lib/commonlibsse-ng")
else
    raise("CommonLibSSE-NG not found in lib/commonlibsse-ng or ../../HairHelmetFix/lib/commonlibsse-ng")
end

-- set project constants
set_project("DynamicHairPhysics")
set_version("1.0.0")
set_license("GPL-3.0")
set_languages("c++23")
set_warnings("allextra")

-- add common rules
add_rules("mode.debug", "mode.release", "mode.releasedbg")
add_rules("plugin.vsxmake.autoupdate")

-- define targets
target("DynamicHairPhysics")
    add_rules("commonlibsse-ng.plugin", {
        name = "Dynamic Hair Physics",
        author = "Dynamic Hair Physics",
        description = "Universal SKSE plugin adding native real-time physics to static hair"
    })

    -- add src files
    add_files("src/**.cpp")
    add_headerfiles("src/**.h")
    add_includedirs("src")
    set_pcxxheader("src/pch.h")

    after_build(function(target)
        local dll = target:targetfile()
        local pdb = target:symbolfile()
        local ini = path.join(os.projectdir(), "config", "DynamicHairPhysics.ini")

        if not os.isfile(dll) then
            raise("Built DLL not found: %s", dll)
        end
        if not os.isfile(ini) then
            raise("Config INI not found: %s", ini)
        end

        -- Always refresh MO2-ready staging folder under DynamicHairPhysics\final
        local final_root = path.join(os.projectdir(), "final")
        local final_dir = path.join(final_root, "SKSE", "Plugins")
        os.mkdir(final_dir)
        os.cp(dll, final_dir)
        os.cp(ini, final_dir)
        print("Staged MO2 package -> " .. final_dir)

        -- Package installable .7z archive from final/ (containing SKSE/)
        -- Nexus naming, same as Dynamic Helmet Hair: "<Mod Name> v<version>[_Test].7z"
        local base_name = "Dynamic Hair Physics v" .. (target:version() or "0.0.0")
        local suffix = "_Test"
        if os.isdir(path.join(os.projectdir(), ".git")) then
            try {
                function()
                    local git_out = os.iorun("git status --porcelain")
                    if git_out and git_out:match("^%s*$") then
                        suffix = ""
                    end
                end
            }
        end
        local archive_name = base_name .. suffix .. ".7z"
        if suffix == "" then
            -- Matching "<Mod Name> v<version> - Source.zip" for GPL source release
            try {
                function()
                    local src_zip = path.join(final_root, base_name .. " - Source.zip")
                    os.tryrm(src_zip)
                    os.execv("git", {"archive", "--format=zip", "-o", src_zip, "HEAD"})
                    print("Packaged source -> " .. src_zip)
                end
            }
        end
        local archive_path = path.join(final_root, archive_name)
        local seven_zip = [[C:\Program Files\xmake\winenv\bin\7z.exe]]
        if not os.isfile(seven_zip) then
            seven_zip = "7z"
        end
        os.tryrm(archive_path)
        try {
            function()
                os.execv(seven_zip, {"a", "-t7z", "-y", archive_path, "SKSE"}, {curdir = final_root})
            end
        }
        if os.isfile(archive_path) then
            print("Packaged archive -> " .. archive_path)
        else
            print("Note: 7z packaging skipped (7z not found or failed)")
        end

        local deploy_dirs = {
            [[F:\Facti\mods\DynamicHairPhysics_Dev\SKSE\Plugins]],
            [[F:\Facti\mods\DynamicHairPhysics\SKSE\Plugins]]
        }
        local deployed_any = false
        for _, deploy_dir in ipairs(deploy_dirs) do
            if os.isdir(deploy_dir) then
                deployed_any = true
                os.cp(dll, deploy_dir)
                print("Copied DLL -> " .. path.join(deploy_dir, path.filename(dll)))
                if pdb and os.isfile(pdb) then
                    os.cp(pdb, deploy_dir)
                    print("Copied PDB -> " .. path.join(deploy_dir, path.filename(pdb)))
                end

                local dest_ini = path.join(deploy_dir, path.filename(ini))
                if not os.isfile(dest_ini) then
                    os.cp(ini, deploy_dir)
                    print("Copied INI -> " .. dest_ini)
                else
                    print("Kept existing INI -> " .. dest_ini)
                end
            end
        end
        if not deployed_any then
            print("Note: No local MO2 deploy directory present, skipping dev copy.")
        end
    end)

target("DynamicHairPhysicsTests")
    set_kind("binary")
    set_default(false)
    set_arch("x64")
    add_files("src/HairAnalyzer.cpp", "src/PhysicsSolver.cpp", "src/DhhCompatCore.cpp", "tests/HairAnalyzerTests.cpp", "tests/PhysicsSolverTests.cpp", "tests/DhhCompatTests.cpp")
    add_includedirs("src")
