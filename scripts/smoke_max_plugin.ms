-- MaxUVEditor 插件加载冒烟脚本（供 3dsmaxbatch.exe 调用）
-- 验证 GUP 已加载并完成菜单注册：菜单栏存在 "MaxUVEditor" 顶级菜单
(
    local sb = stringStream ""
    local found = menuMan.findMenu "MaxUVEditor"
    format "SMOKE_MENU_FOUND=%\n" (found != undefined) to:sb
    if found != undefined do
    (
        local mainBar = menuMan.getMainMenuBar()
        local inBar = false
        if mainBar != undefined do
        (
            for i = 1 to mainBar.numItems() do
            (
                local it = mainBar.getItem i
                if it != undefined and it.getTitle() == "MaxUVEditor" do inBar = true
            )
        )
        format "SMOKE_MENU_ATTACHED=%\n" inBar to:sb
    )

    local logPath = (getFilenamePath (getSourceFileName())) + "max_smoke.txt"
    local f = createFile logPath
    if f != undefined do
    (
        format "%" (sb as string) to:f
        close f
    )
    format "SMOKE_RESULT: %\n" (sb as string)
)
