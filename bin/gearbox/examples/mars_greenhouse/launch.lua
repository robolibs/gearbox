local function listening(path)
  local stream=oslo.stream.connect(path,200)
  if not stream then return false end
  stream:close()
  return true
end

local function display()
  local runtime=os.getenv("XDG_RUNTIME_DIR")
  local wayland=os.getenv("WAYLAND_DISPLAY")
  local candidates={}
  if runtime and wayland and wayland~="" then
    candidates[#candidates+1]=wayland:match("^/") and wayland or runtime.."/"..wayland
  end
  if runtime then
    for _, path in ipairs(oslo.fs.glob(runtime.."/wayland-*")) do
      if path:match("/wayland%-%d+$") then candidates[#candidates+1]=path end
    end
  end
  for _, path in ipairs(candidates) do
    if listening(path) then return "wayland",path end
  end
  local x11=os.getenv("DISPLAY")
  if x11 and x11~="" then return "x11",x11 end
  for _, path in ipairs(oslo.fs.glob("/tmp/.X11-unix/X*")) do
    local id=path:match("/X(%d+)$")
    if id and listening(path) then return "x11",":"..id end
  end
  error("No desktop display found. Use oslo make capture-mars-greenhouse for an offscreen render.")
end

local kind,socket=display()
if arg[1]=="--display-check" then
  print(kind.." "..socket)
  return
end
local args
if kind=="wayland" then
  args={"env","-u","WAYLAND_SOCKET","-u","DISPLAY","WINIT_UNIX_BACKEND=wayland","WAYLAND_DISPLAY="..socket}
else
  args={"env","-u","WAYLAND_SOCKET","-u","WAYLAND_DISPLAY","WINIT_UNIX_BACKEND=x11","DISPLAY="..socket}
end
args[#args+1]="GEARBOX_NAME=ares"
if #oslo.fs.glob("/run/opengl-driver/lib/*")==0 then args[#args+1]="nixVulkan" end
for _,item in ipairs({"./target/release/gearbox","launch","--scenario","ares"}) do
  args[#args+1]=item
end
local result=oslo.run(args)
assert(result.ok,"Gearbox exited unsuccessfully")
