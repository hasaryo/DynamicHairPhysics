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

-- Compiles the compute shaders of the "AMD TressFX" physics mode into build/generated/StrandShaders.h. The order is Gpu::Shader's.
rule("strand.shaders")
    before_build(function(target)
        import("core.project.depend")
        import("async.runjobs")
        local sim, sdf = "tressfx/TressFXSimulation.hlsl", "tressfx/TressFXSDFCollision.hlsl"
        local shaders = {
            { sim, "IntegrationAndGlobalShapeConstraints" }, { sim, "CalculateStrandLevelData" }, { sim, "LocalShapeConstraints" },
            { sim, "RemoveKinks" }, { sim, "GatherNeighbours" }, { sim, "HoldTogether" }, { sim, "LengthConstriantsWindAndCollision" },
            { sim, "SolveStrandLength" },
            { sdf, "InitializeSignedDistanceField" }, { sdf, "ConstructSignedDistanceField" }, { sdf, "FinalizeSignedDistanceField" },
            { sdf, "SpreadSignedDistanceField" }, { sdf, "DrapeSignedDistanceField" }, { sdf, "CollideStrandsWithSdf" }, { sdf, "MeasureRestMargins" },
            { "SkinCollider.hlsl", "SkinCollider" }, { "InsideMarks.hlsl", "MarkInside" },
            { "MeshSkin.hlsl", "MeasureMeshGaps" }, { "MeshSkin.hlsl", "SkinMesh" }, { "MeshSkin.hlsl", "KeepMeshTogether" }, { "MeshSkin.hlsl", "FinishMesh" },
        }
        local root = path.join(os.projectdir(), "shaders")
        local out = path.join(os.projectdir(), "build", "generated")
        local header = path.join(out, "StrandShaders.h")
        depend.on_changed(function()
            local found = os.files("C:/Program Files (x86)/Windows Kits/10/bin/10.*/x64/fxc.exe")
            table.sort(found)
            local fxc = assert(found[#found], "fxc.exe not found: install the Windows SDK")
            os.mkdir(path.join(out, "strands"))
            runjobs("strand shaders", function(index)
                local file, entry = shaders[index][1], shaders[index][2]
                os.vrunv(fxc, { "/nologo", "/T", "cs_5_0", "/E", entry, "/O3", "/Qstrip_debug", "/Vn", "k" .. entry, "/Fh", path.join(out, "strands", entry .. ".h"), file }, { curdir = root })
            end, { total = #shaders, comax = 4 })
            local lines = { "// Generated from shaders/ by xmake.lua.", "#pragma once", "#include <cstddef>", "using BYTE = unsigned char;" }
            for _, s in ipairs(shaders) do
                table.insert(lines, '#include "strands/' .. s[2] .. '.h"')
            end
            table.insert(lines, "namespace DynamicHairPhysics::Strands::Shaders {")
            table.insert(lines, "struct Code { const char* name; const BYTE* data; std::size_t size; };")
            table.insert(lines, "inline constexpr Code kAll[]{")
            for _, s in ipairs(shaders) do
                table.insert(lines, string.format('{ "%s", k%s, sizeof(k%s) },', s[2], s[2], s[2]))
            end
            table.insert(lines, "}; }")
            io.writefile(header, table.concat(lines, "\n") .. "\n")
        end, { files = table.join(os.files(path.join(root, "**.hlsl")), path.join(os.projectdir(), "xmake.lua")), dependfile = path.join(out, "StrandShaders.d"), changed = not os.isfile(header) })
    end)
rule_end()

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
    add_rules("strand.shaders")
    add_includedirs("build")  -- generated/StrandShaders.h
    add_defines("NOMINMAX")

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

        -- Package installable FOMOD .7z archive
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

        -- Stage a FOMOD installer layout (same structure as Dynamic Helmet Hair):
        -- 00 Core holds the DLL; 01-06 hold one INI preset per NPC mode x menu choice.
        local proj = os.projectdir()
        local stage = path.join(proj, "build", "pkg_fomod")
        os.tryrm(stage)
        os.mkdir(path.join(stage, "fomod"))
        local info_xml = io.readfile(path.join(proj, "fomod", "info.xml"))
        info_xml = info_xml:gsub("<Version>[^<]*</Version>", "<Version>" .. (target:version() or "0.0.0") .. "</Version>")
        io.writefile(path.join(stage, "fomod", "info.xml"), info_xml)
        os.cp(path.join(proj, "fomod", "ModuleConfig.xml"), path.join(stage, "fomod", "ModuleConfig.xml"))
        os.cp(path.join(proj, "README.txt"), path.join(stage, "README.txt"))
        os.cp(path.join(proj, "NOTICE.txt"), path.join(stage, "NOTICE.txt"))
        local core_dir = path.join(stage, "00 Core", "SKSE", "Plugins")
        os.mkdir(core_dir)
        os.cp(dll, core_dir)

        local base_ini = io.readfile(ini)
        local presets = {
            {"01 INI Preset - Player Only",    "false", "false", "false"},
            {"02 INI Preset - Followers Only", "true",  "true",  "false"},
            {"03 INI Preset - All NPCs",       "true",  "false", "false"},
            {"04 SMF Preset - Player Only",    "false", "false", "true"},
            {"05 SMF Preset - Followers Only", "true",  "true",  "true"},
            {"06 SMF Preset - All NPCs",       "true",  "false", "true"},
        }
        local pack_items = {"a", "-t7z", "-y", archive_path, "fomod", "00 Core", "README.txt", "NOTICE.txt"}
        for _, p in ipairs(presets) do
            local text = base_ini
            local function set_key(k, v)
                text = text:gsub("(\n" .. k .. " = )[^\r\n]*", "%1" .. v)
            end
            set_key("bEnableNPCs", p[2])
            set_key("bFollowersOnly", p[3])
            set_key("bEnableSMFMenu", p[4])
            local dir = path.join(stage, p[1], "SKSE", "Plugins")
            os.mkdir(dir)
            io.writefile(path.join(dir, path.filename(ini)), text)
            table.insert(pack_items, p[1])
        end

        try {
            function()
                os.execv(seven_zip, pack_items, {curdir = stage})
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
    add_files("src/HairAnalyzer.cpp", "src/PhysicsSolver.cpp", "src/DhhCompatCore.cpp", "src/StaticHairBuffers.cpp", "tests/HairAnalyzerTests.cpp", "tests/PhysicsSolverTests.cpp", "tests/DhhCompatTests.cpp", "tests/StaticHairTests.cpp")
    add_files("src/StrandTracer.cpp", "src/strands/*.cpp", "tests/StrandTests.cpp")
    add_rules("strand.shaders")
    add_includedirs("src", "build")
    add_defines("NOMINMAX")
    add_syslinks("d3d11")
