import { Workbook, SpreadsheetFile, FileBlob } from '@oai/artifact-tool';
import fs from 'node:fs/promises';
import assert from 'node:assert/strict';
const wb = Workbook.create({defaultFont:'Helvetica Neue'});
if(process.argv.includes('--help')) {
    console.log(wb.help('range.hyperlink',{include:'index,examples,notes',maxChars:1200}).ndjson);
    process.exit(0);
}
const outDir='outputs/01a2712f-881a-7df0-8035-bbac305f1fc5';
const path=outDir+'/北极星六电机方向与零位记录表.xlsx';
const dir='local/diagnostics/northstar/check-20261221';
const a=wb.worksheets.add('方向与零位'), b=wb.worksheets.add('项目与实测');
const navy='#163854', teal='#096B70', line='#C4D5DE', soft='#E4F2F1', ink='#20384C', gold='#FFF1C9';
const fnt=(color=ink,bold=false,size=10)=>({name:'Helvetica Neue',size,bold,color});
const R=(s,k)=>s.getRange(k);
const V=(s,k,v)=>{R(s,k).values=[[v]]};
const F=(s,k,v)=>{R(s,k).formulas=[[v]]};
const row=(s,n,x)=>{s.getRangeByIndexes(n-1,1,1,x.length).values=[x]};
const stripe=(s,n)=>R(s,'B'+n+':I'+n);
function base(s,title,widths,n) {
    s.printLayout={orientation:'landscape',fitToPage:true,fitToWidth:1,fitToHeight:1,
        margins:{left:.27,right:.27,top:.31,bottom:.31,footer:.11,header:.11}};
    s.showGridLines=false;
    const t=R(s,'A1:I'+n);
    t.format.font=fnt();
    t.format.verticalAlignment='center';
    t.format.rowHeight=18;
    R(s,'A1:A'+n).format.columnWidth=2;
    widths.forEach((w,j)=>s.getRangeByIndexes(0,j+1,n,1).format.columnWidthPx=w);
    for(const k of [1,4])stripe(s,k).format.rowHeight=6;
    V(s,'B2',title);
    stripe(s,2).format.rowHeight=26;
    stripe(s,2).format.font=fnt(navy,true,14);
    stripe(s,2).format.borders={bottom:{style:'thin',color:teal}};
    V(s,'B3',s.name);
    R(s,'B3').format.font=fnt(teal,true);
}
function band(s,n,label) {
    V(s,'A'+n,'x');
    R(s,'A'+n).format.font=fnt('#C9D9DC');
    V(s,'B'+n,label);
    let r=stripe(s,n);
    r.format.fill=soft;r.format.font=fnt(teal,true);
    r.format.rowHeight=21;
    r.format.borders={preset:'outside',style:'thin',color:'#B2D6D6'};
    stripe(s,n+1).format.rowHeight=5;
}
function head(s,n,labels) {
    row(s,n,labels);
    const t=stripe(s,n);
    t.format.fill='#F0F3F6';t.format.font=fnt(navy,true);
    t.format.horizontalAlignment='center';t.format.rowHeight=25;t.format.wrapText=true;
}
function body(s,lo,hi,h){
    for(let i=lo;i<=hi;i++){
        const t=stripe(s,i);
        t.format.rowHeight=h;
        if(i%2===0)t.format.fill='#F6F9FB';
        t.format.borders={bottom:{style:'thin',color:'#DDE8EC'}};
        R(s,'B'+i).format.font=fnt(navy,true);
    }
}
function input(s,k) {
    const t=R(s,k);t.format.fill=gold;t.format.font=fnt('#124880');
    t.format.borders={insideHorizontal:{style:'thin',color:'#E2D7B9'},insideVertical:{style:'thin',color:'#E2D7B9'},bottom:{style:'thin',color:'#E2D7B9'}};
}
function pick(s,k,values) {
    R(s,k).dataValidation={rule:{type:'list',values}};
}
function note(s,n,message,alert=false) {
    V(s,'B'+n,message);const t=stripe(s,n);
    t.format.font=fnt(alert?'#963D23':'#3F5667',alert);
    t.format.rowHeight=19;
    if(alert)t.format.fill='#FCE9DC';
}
function warn(s,k,cond) {
    R(s,k).conditionalFormats.addCustom(cond,{fill:'#FCE4DD',font:{bold:true,color:'#8C2518'}});
}
const wheel=['左轮 1','右轮 2'], joint=['左前 3','左后 4','右前 5','右后 6'];
const ids=['0x201','0x202','0x013','0x014','0x015','0x016'];
const pos=wheel.concat(joint);
const raw=await fs.readFile('local/diagnostics/northstar/can1-20261217/CAN1-20261221-193247.txt','utf8');
const readings=[...raw.matchAll(/CAN1 LISTEN ms=(\d+) init=0 total=(\d+) ids=1 err=(\d+) overrun=0 drop=0\s+RX 0x202 \+(\d+) last_ms=\d+ data=([0-9a-f]+)\s+DELTA 0x201=0 0x202=(\d+) 0x013=0 0x014=0 0x015=0 0x016=0/gi)].map(m=>{
    assert.equal(m[4],m[6]);
    const z=Buffer.from(m[5],'hex');assert.equal(z.length,8);
    return [+m[1],+m[2],+m[4],m[5].toUpperCase(),z.readUInt16BE(0),z.readInt16BE(2),z[6],+m[3]];
});
assert.equal(readings.length,7);
base(b,'北极星六电机配置与上电回报',[100,139,111,182,114,116,117,154],31);
note(b,5,'2026 年 12 月 21 日 19:32　MC02 的 CAN1 只监听，速率 1 Mbit/s。六台经分电板同线，上电接线信息由现场提供。');
band(b,6,'01   项目约定与现场结果');
head(b,8,['实物位置','项目指令帧','预期反馈','项目设备','记录模式','现场回报','现场模式','仍需核对']);
const sourceRows=pos.map((p,i)=>[p,i<2?'0x200 槽 '+(i+1):'0x00'+(i+1),ids[i],i<2?'M3508 / C620':'DM-J8009-2EC',i<2?'电流':'MIT',i===1?'0x202':'未见',i<2?'不适用':'未读',i===0?'分支与编号':i===1?'重复帧与归属':i===5?'复装相位及回报':'地址及模式']);
R(b,'B9:I14').values=sourceRows;body(b,9,14,20);
R(b,'C9:H14').format.horizontalAlignment='center';
R(b,'G9:G14').format.font=fnt('#973F25',true);
note(b,15,'右后 6 号在 12 月 20 日空载标定后，五项辨识值恢复非零。冷启动记录为 MIT 模式，不能代替本次实车回读。');
note(b,16,'四关节型号按项目记录填写。现场曾称 8009P，需核对铭牌。MIT 指关节控制模式，单靠反馈编号不能确认。');
stripe(b,17).format.rowHeight=9;
band(b,18,'02   只监听采样，原始内容取每组最后一帧');
head(b,20,['板时（ms）','累计接收帧数','0x202 增量','原始 8 字节','转子角码','转速（rpm）','温度（℃）','累计接收错误']);
R(b,'B21:I27').values=readings;body(b,21,27,16);
R(b,'B21:I27').format.horizontalAlignment='right';
for(const ref of ['B21:D27','F21:I27'])R(b,ref).setNumberFormat('#,##0');
R(b,'E21:E27').setNumberFormat('@');
note(b,28,'七次末帧内容相同。只监听不会应答，可能存在重发。转速和温度仅为报文字段，未证实读数实时更新。',true);
V(b,'B29','区间均值'); F(b,'C29','=(C27-C21)*1000/(B27-B21)');R(b,'C29').setNumberFormat('#,##0.0" 帧/秒"');
V(b,'D29','队列溢出'); V(b,'E29',0);V(b,'F29','丢弃');V(b,'G29',0);V(b,'H29','来源');V(b,'I29','COM15 串口采样');
stripe(b,29).format.font=fnt(navy,true);
for(const key of ['D29','F29','H29'])R(b,key).format.horizontalAlignment='center';
for(const key of ['E29','G29'])R(b,key).format.horizontalAlignment='center';
note(b,30,'19:36 复测仍只见 0x202，三组末帧与上表相同，累计接收错误仍为 16。没有证据表明其余五台已完成通信核对。');
const links=[['B31','六机地址','https://github.com/magixx259/Northstar/blob/main/docs/hardware/2026-12-18-motor-ids/README.md#addresses'],['C31','关节串口记录','https://github.com/magixx259/Northstar/blob/main/docs/hardware/2026-12-18-motor-ids/evidence/joints-after-uart.csv'],['D31','6 号复核','https://github.com/magixx259/Northstar/blob/main/docs/hardware/2026-12-20-rr6-calibration/README.md'],['E31','大疆 C620 第 33 页','https://rm-static.djicdn.com/tem/17348/RoboMaster%20C620%20Brushless%20DC%20Motor%20Speed%20Controller%20V1.01.pdf#page=33'],['F31','只监听模式','https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=71']];
for(const [c,l,u] of links){
    F(b,c,'=HYPERLINK("'+u+'","'+l+'")');
    R(b,c).format.font={...fnt('#13578E'),underline:'single'};
}
base(a,'北极星六电机方向与机械零位',[104,111,121,170,125,118,142,129],31);
note(a,5,'本轮只监听。仅见 0x202 重复帧，尚未确认对应实物。保持失能，暂不执行方向试转、写零或整车联动。',true);
row(a,6,['记录日期',null,'记录人',null,'基准照片号',null,'复核人',null]);
for(const c of ['C6','E6','G6','I6'])input(a,c);
R(a,'C6').setNumberFormat('yyyy-mm-dd');
stripe(a,6).format.rowHeight=23;
band(a,7,'01   方向核对，按车头朝前区分左右');
head(a,9,['位置','预期反馈','实物反馈 ID','物理正向定义','位置与更新','正向时读数','测量方向系数','记录或照片号']);
body(a,10,15,26);
for(const c of ['D10:D15','E12:E15','F10:G15','I10:I15'])input(a,c);
R(a,'D10:D15').setNumberFormat('@');
R(a,'C10:D15').format.horizontalAlignment='center';
R(a,'F10:G15').format.horizontalAlignment='center';
R(a,'H10:H15').format.horizontalAlignment='right';
pick(a,'F10:F15',['未核实','已核实','重复或异常']);
pick(a,'G10:G15',['正向增加','正向减小','不变','跨界或异常']);
for(let i=10;i<16;i++){
    F(a,'B'+i,"='项目与实测'!B"+(i-1));
    F(a,'C'+i,"='项目与实测'!D"+(i-1));
    if(i<12)V(a,'E'+i,'车轮向车头滚动');
    F(a,'H'+i,'=IF(D'+i+'="","待确认",IF(OR(D'+i+'<>C'+i+',COUNTIF($D$10:$D$15,D'+i+')>1),"查编号",IF(OR(F'+i+'<>"已核实",TRIM(E'+i+')=""),"待核实",IF(G'+i+'="正向增加",1,IF(G'+i+'="正向减小",-1,"待测")))))');
}
R(a,'H10:H15').setNumberFormat('+0;-0;0');
warn(a,'H10:H15','=OR(H10="查编号",F10="重复或异常",G10="跨界或异常")');
note(a,16,'先确认实物与反馈一一对应、数据持续更新，再选“已核实”。四关节需写明观察侧、传动件和正向，不能按左右镜像猜符号。');
note(a,17,'轮端按前进方向的有符号转速判定，正转速选“正向增加”。总减速比为 268∶17，轮子不设绝对零位。');
note(a,18,'关节按指定正向的连续位置变化判定。方向系数只记录测量方向，不代表电流或力矩指令方向。');
stripe(a,19).format.rowHeight=8;
band(a,20,'02   关节基准复测，角度单位为弧度（rad）');
head(a,22,['位置','带动构件','链轮标记','机械姿态或夹具','首次读数','回位复测','复测减首次','断电重启复测']);
body(a,23,26,28);
for(const c of ['C23:G26','I23:I26'])input(a,c);
R(a,'F23:I26').format.horizontalAlignment='right';R(a,'F23:I26').setNumberFormat('0.0000;-0.0000;0.0000');
for(let i=23;i<=26;i++){
    F(a,'B'+i,'=B'+(i-11));
    F(a,'H'+i,'=IF(COUNT(F'+i+':G'+i+')<2,"待测",IF(ABS(G'+i+'-F'+i+')>PI(),"查跨圈",G'+i+'-F'+i+'))');
}
warn(a,'H23:H26','=H23="查跨圈"');
note(a,27,'机械基准由同一姿态、工装或对位标记确定。先留照片和链轮相位。未确认构件归属、参考姿态或数据连续性时留空。');
note(a,28,'复测差只用于观察重复性。出现角度跳变时先核对圈数。启动角、电气偏移和驱动器机械偏移均不能代替装车零位。');
note(a,29,'6 号曾脱开传动做空载标定，先核对复装相位。项目冷启动位置 2.8904 rad 仅作历史记录，不填入零位。');
stripe(a,30).format.rowHeight=7;
note(a,31,'安全要求　断动力后再检查接线和做标记。车体与腿部须有独立支撑，避免连杆夹伤。表格不写入任何设备参数。',true);
wb.recalculate();
await fs.mkdir(outDir,{recursive:true});
const xlsx=await SpreadsheetFile.exportXlsx(wb);
await xlsx.save(path);
const saved=await SpreadsheetFile.importXlsx(await FileBlob.load(path));
for(const [j,s] of [a,b].entries()){
    const sheet=saved.worksheets.getItemAt(j);
    assert.equal(sheet.name,s.name);
    const blob=await saved.render({sheetName:s.name,range:'A1:I31',scale:1,format:'png'});
    await fs.writeFile(dir+'/review'+j+'.png',new Uint8Array(await blob.arrayBuffer()));
}
const x=saved.worksheets.getItemAt(0),y=saved.worksheets.getItemAt(1);
console.log('initial',JSON.stringify(R(x,'H10:H15').values),R(y,'C29').values,R(y,'B31:F31').values);
console.log((await saved.inspect({kind:'match',searchTerm:'#REF!|#DIV/0!|#VALUE!|#NAME\\?|#N/A|#NUM!|#NULL!|#SPILL!|#CALC!',options:{useRegex:true,maxResults:10},maxChars:350})).ndjson);
console.log((await saved.inspect({kind:'table',range:'项目与实测!B9:I14',include:'values,formulas',tableMaxRows:6,tableMaxCols:8,maxChars:520})).ndjson);
assert.deepEqual(R(x,'C10:C15').values.flat(),ids);
assert.deepEqual(R(y,'B21:I27').values,readings);
assert.ok(Math.abs(R(y,'C29').values[0][0]-44142/6.003)<.01);
for(const i of [10,12,15]){
    assert.equal(R(x,'H'+i).values[0][0],'待确认');
    V(x,'D'+i,ids[i-10]);V(x,'G'+i,'正向增加');
    assert.equal(R(x,'H'+i).values[0][0],'待核实');
    V(x,'F'+i,'已核实');if(i>11)V(x,'E'+i,'观察方向待测样例');
    assert.equal(R(x,'H'+i).values[0][0],1);
    V(x,'G'+i,'正向减小');assert.equal(R(x,'H'+i).values[0][0],-1);
}
V(x,'D11','0x201');assert.equal(R(x,'H10').values[0][0],'查编号');
for(const i of [23,24,26]){
    assert.equal(R(x,'H'+i).values[0][0],'待测');
    V(x,'F'+i,0);assert.equal(R(x,'H'+i).values[0][0],'待测');
    V(x,'G'+i,0);assert.equal(R(x,'H'+i).values[0][0],0);
    V(x,'G'+i,4.5);assert.equal(R(x,'H'+i).values[0][0],'查跨圈');
}
console.log('verified');
