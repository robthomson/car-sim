-- CarSim system tool entry point.

-- Keep loadfile private to this script and its modules.
local loadfile, compileNext = loadfile, function() end
if system.compile and os.stat then
  loadfile, compileNext = assert(loadfile("bytecode.lua"))("SCRIPTS:/carsim/")
end
local function withCompiler(wakeup)
  if not wakeup then return end
  return function(...)
    compileNext()
    return wakeup(...)
  end
end

local sim = assert(loadfile("sim.lua"))()

local function init()
  local ok, icon = pcall(lcd.loadMask, "gfx/icon.png")
  system.registerSystemTool({
    name = "CarSim",
    icon = ok and icon or nil,
    create = sim.create,
    wakeup = withCompiler(sim.wakeup),
    event = sim.event,
    paint = sim.paint,
    close = sim.close,
  })
end

return {init = init}
