from pathlib import Path
import subprocess as sp,os,sys,struct
os.chdir(Path(__file__).parent)
gcc=next(Path('C:/ST').glob('*/STM32CubeIDE/plugins/*gnu-tools*/tools/bin/arm-none-eabi-gcc.exe'),None)
prefix=str(gcc.parent/'arm-none-eabi-') if gcc else 'arm-none-eabi-'
def run(tool,*args):
    sp.run([prefix+tool,*args],check=True,creationflags=getattr(sp,'CREATE_NO_WINDOW',0))
out=Path('build')
out.mkdir(exist_ok=True)
base=out/'BlueBird'
cpu='-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard'.split()
flags='-DSTM32L476xx -Iconfig -ICMSIS -O2 -g3 -ffunction-sections -fdata-sections -fno-strict-aliasing -std=gnu11 -Wall -Werror'.split()
# Middleware cannot include application headers. Drivers see shared config.h, CMSIS and their own headers.
driver_paths = ['-IDriver', '-IDriver/Motor']
mid_paths = ['-IMid', '-IMid/Communiocation', *driver_paths]
include_paths = {
    'App': ['-IApp', *mid_paths],
    'Mid': mid_paths,
    'Driver': driver_paths,
    'CMSIS': [],
}
objs=[]
for src in [*sorted(Path('App').rglob('*.c')),*sorted(Path('Mid').rglob('*.c')),*sorted(Path('Driver').rglob('*.c')),*Path('CMSIS').glob('*.c'),*Path('CMSIS').glob('*.s')]:
    obj=out/(src.stem+'.o')
    if obj in objs:
        raise ValueError(f'Duplicate object name: {obj}')
    run('gcc',*cpu,*flags,*include_paths[src.parts[0]],'-c',src,'-o',obj)
    objs.append(obj)
run('gcc',*cpu,'-TSTM32L476VGTX_FLASH.ld','-Wl,--gc-sections,-Map=build/BlueBird.map','--specs=nano.specs','-nostartfiles',*objs,'-lm','-o',base.with_suffix('.elf'))
for fmt,ext in [('ihex','.hex'),('binary','.bin')]:
    run('objcopy','-O',fmt,base.with_suffix('.elf'),base.with_suffix(ext))
run('size',base.with_suffix('.elf'))
data=base.with_suffix('.bin').read_bytes()
sp0,reset=struct.unpack_from('<II',data)
assert 0x20000000<sp0<=0x20018000 and 0x08000000<reset<0x08000000+len(data) and reset&1
print(f'Vectors OK: SP={sp0:#x}, Reset={reset:#x}')

symbols=sp.check_output([prefix+'nm',base.with_suffix('.elf')],text=True,creationflags=getattr(sp,'CREATE_NO_WINDOW',0))
addr={x.split()[2]:int(x.split()[0],16) for x in symbols.splitlines() if len(x.split())==3}
for name,index in [('Reset_Handler',1),('SysTick_Handler',15),('USART2_IRQHandler',16+38)]:
    assert struct.unpack_from('<I',data,index*4)[0]==addr[name]|1
if 'serial_receiver_poll' in addr:
    assert struct.unpack_from('<I',data,(16+37)*4)[0]==(addr['USART1_IRQHandler']|1)
    assert 'ANO_NRF_Check_Event' not in addr
else:
    assert 'ANO_NRF_Check_Event' in addr
for name in ['MpuGetData','FlightPidControl','MotorControl','GetAngle','main_loop']:
    assert name in addr,name
assert len(data)<=1024*1024
image={}
high=0
for line in base.with_suffix('.hex').read_text().splitlines():
    row=bytes.fromhex(line[1:])
    assert sum(row)%256==0 and len(row)==5+row[0]
    if row[3]==4: high=int.from_bytes(row[4:6],'big')<<16
    if row[3]==0:
        start=high+int.from_bytes(row[1:3],'big')-0x08000000
        assert start>=0 and start+row[0]<=len(data)
        image.update(enumerate(row[4:-1],start))
assert bytes(image.get(i,0) for i in range(len(data)))==data
print('PASS: IRQ vectors, application symbols, HEX checksum and BIN comparison')
