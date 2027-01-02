import { type View } from "./receiver";
import { motionTimes } from "./state";

type Point = { x: number; y: number; breakBefore: boolean };
let points: Point[] = [];
let epoch: string | null = null, segment: number | null = null;
let lastPair: number | null = null, interrupted = true, dirty = true;
let lastDraw = -Infinity;
const set = (id: string, value: string) => {
    const e = document.getElementById(id);
    if (e && e.textContent !== value) e.textContent = value;
};
const scaled = (n: number, scale: number) => {
    const s = (n/scale).toFixed(3);
    return s === "-0.000" ? "0.000" : s;
};

// 1–2–5 metric grid; a shared world scale on both axes.
export function metricStep(minimum: number): number {
    const decade=10**Math.floor(Math.log10(minimum));
    return ([1,2,5,10].find(n=>n*decade>=minimum) ?? 10)*decade;
}

export function describeMotion(view: View): { state: string; current: boolean } {
    const m = view.motion, f = view.frame;
    if (!m || !f) return {state:"Unavailable",current:false};
    if (m.status === "unavailable") return {state:"Unavailable · " + m.reason.replaceAll("_"," "),current:false};
    const [w,a] = motionTimes(m);
    const current = view.status === "valid" && view.connected && view.wheels === "available"
        && f.operation.state === "armed" && f.time_us-w <= 7000 && f.time_us-a <= 7000;
    return {state:current ? (m.status === "baseline" ? "Baseline" : "Conditional · current") : "Historical",current};
}

// Show only coordinates supplied by the producer. No interpolation across
// missing/invalid states or epochs and no pose integration in the browser.
export function updateMotion(view: View) {
    const f = view.frame, m = view.motion;
    const desc = describeMotion(view);
    set("motion-status",desc.state);
    const id = f?.stream_id ?? null;
    if (id !== epoch) {
        epoch=id; segment=null; points=[]; lastPair=null; interrupted=true; dirty=true;
    }
    if (!m || m.status==="unavailable") {
        interrupted=true;
        for(const key of ["x","y","speed","heading","yaw","gyro","time","window"]) set("motion-"+key,"—");
    } else {
        const [w,a]=motionTimes(m);
        if(segment!==m.segment_id) {
            segment=m.segment_id; points=[]; lastPair=null; interrupted=true; dirty=true;
        }
        set("motion-time",scaled(w,1000)+" / "+scaled(a,1000)+" ms");
        if(m.status==="conditional") {
            set("motion-x",scaled(m.x_um,1000000)+" m");
            set("motion-y",scaled(m.y_um,1000000)+" m");
            set("motion-window",scaled(w-m.rate_start_wheel_us,1000)+" ms");
            set("motion-speed",scaled(m.forward_um_s,1000000)+" m/s");
            set("motion-heading",scaled(m.relative_heading_mdeg,1000)+" °");
            set("motion-yaw",scaled(m.wheel_yaw_mdeg_s,1000)+" °/s");
            set("motion-gyro",scaled(m.gyro_up_mdeg_s,1000)+" °/s");
            if(desc.current && w!==lastPair) {
                points.push({x:m.x_um/1e6,y:m.y_um/1e6,breakBefore:interrupted || (lastPair!==null && w-lastPair>100000)});
                if(points.length>3600) points.shift();
                lastPair=w; interrupted=false; dirty=true;
            }
        } else {
            for(const key of ["x","y","speed","heading","yaw","gyro","window"]) set("motion-"+key,"—");
        }
        if(!desc.current) interrupted=true;
    }
    const canvas=document.getElementById("motion-path") as HTMLCanvasElement|null;
    if (!canvas) return;
    const width=Math.max(1,Math.floor(canvas.clientWidth));
    const height=180;
    if(canvas.width!==width || canvas.height!==height) {canvas.width=width;canvas.height=height;dirty=true;}
    set("motion-path-state", points.length ? (desc.current ? "Conditional trajectory" : "Historical trajectory") : "No trajectory");
    const now = performance.now();
    if(!dirty || (points.length && now-lastDraw<50)) return;
    lastDraw=now; dirty=false;
    const ctx=canvas.getContext("2d"); if(!ctx) return;
    ctx.clearRect(0,0,width,height);
    if(points.length===0) return;
    let minX=0,maxX=0,minY=0,maxY=0;
    for(const p of points){ minX=Math.min(minX,p.x);maxX=Math.max(maxX,p.x);minY=Math.min(minY,p.y);maxY=Math.max(maxY,p.y); }
    const left=48, right=Math.max(left+1,width-12), top=18, bottom=height-28;
    const plotW=right-left, plotH=bottom-top;
    const scale=Math.min(plotW/Math.max(.02,maxX-minX),plotH/Math.max(.02,maxY-minY));
    const cx=(minX+maxX)/2, cy=(minY+maxY)/2;
    const screen=(p:Point)=>[(left+right)/2+(p.x-cx)*scale,(top+bottom)/2-(p.y-cy)*scale];
    const [ox,oy]=screen({x:0,y:0,breakBefore:true});
    const step=metricStep(64/scale);
    const label=(n:number)=> Number(n.toPrecision(10)).toString();
    ctx.font="11px sans-serif"; ctx.lineWidth=1;
    ctx.fillStyle="#94a3b8"; ctx.strokeStyle="#334155";
    const grid=(min:number,max:number,draw:(v:number)=>void)=>{
        for(let i=Math.ceil(min/step);i<=Math.floor(max/step);i++) draw(i*step);
    };
    grid(cx-plotW/(2*scale),cx+plotW/(2*scale),v=>{
        const [x]=screen({x:v,y:0,breakBefore:true});
        ctx.beginPath();ctx.moveTo(x,top);ctx.lineTo(x,bottom);ctx.stroke();
        ctx.textAlign="center";ctx.fillText(label(v),x,bottom+13);
    });
    grid(cy-plotH/(2*scale),cy+plotH/(2*scale),v=>{
        const [,y]=screen({x:0,y:v,breakBefore:true});
        ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();
        ctx.textAlign="right";ctx.fillText(label(v),left-5,y+4);
    });
    ctx.strokeStyle="#64748b";ctx.beginPath();ctx.moveTo(left,oy);ctx.lineTo(right,oy);ctx.moveTo(ox,top);ctx.lineTo(ox,bottom);ctx.stroke();
    ctx.textAlign="left";ctx.fillText("y left (m)",4,11);
    ctx.textAlign="right";ctx.fillText("x forward (m)",right,height-1);
    ctx.strokeStyle="#38bdf8";ctx.lineWidth=2;ctx.beginPath();
    for(let i=0;i<points.length;i++){ const p=points[i], [x,y]=screen(p); if(i===0||p.breakBefore)ctx.moveTo(x,y);else ctx.lineTo(x,y);}
    ctx.stroke();
    const [x,y]=screen(points[points.length-1]);ctx.fillStyle="#38bdf8";ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);ctx.fill();
}
