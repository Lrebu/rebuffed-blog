import{o as ir,a as nr,i as lr}from"./lifecycle.BxwPj4FK.js";import{ah as sr,a8 as or,aI as cr,aJ as ur,aK as Je,u as Qe,aL as dr,ac as Ze,aM as vr,_ as ta,aN as St,aO as ea,a5 as fe,aP as fr,m as M,f as nt,t as Ft,g as t,a as q,p as mr,b as pr,aQ as Ue,d as ot,s,h as d,aA as Mt,e as l,r as n,o as gr,c as gt}from"./template.BaqiWmtP.js";import{a as hr,s as et}from"./render.CxzZ0QKq.js";import{i as $}from"./if.D09xHUiu.js";import{e as br,i as yr}from"./each.DDsS6On4.js";import{s as C,a as W,c as He}from"./props.BD0B52Eo.js";import{e as c}from"./utils.CVm-Hh8O.js";import{s as Ke}from"./event-modifiers.gvea_hMH.js";import{I as m}from"./client-icons.BOcaLb5u.js";import{m as Tt}from"./config.CcMbRdaA.js";import{I as A}from"./zh_TW.5t_ZV_nd.js";import{i as I}from"./translation.CkDxfeEu.js";const xr=()=>performance.now(),at={tick:i=>requestAnimationFrame(i),now:()=>xr(),tasks:new Set};function aa(){const i=at.now();at.tasks.forEach(r=>{r.c(i)||(at.tasks.delete(r),r.f())}),at.tasks.size!==0&&at.tick(aa)}function _r(i){let r;return at.tasks.size===0&&at.tick(aa),{promise:new Promise(p=>{at.tasks.add(r={c:i,f:p})}),abort(){at.tasks.delete(r)}}}function qt(i,r){Ze(()=>{i.dispatchEvent(new CustomEvent(r))})}function wr(i){if(i==="float")return"cssFloat";if(i==="offset")return"cssOffset";if(i.startsWith("--"))return i;const r=i.split("-");return r.length===1?r[0]:r[0]+r.slice(1).map(p=>p[0].toUpperCase()+p.slice(1)).join("")}function Xe(i){const r={},p=i.split(";");for(const y of p){const[f,g]=y.split(":");if(!f||g===void 0)break;const B=wr(f.trim());r[B]=g.trim()}return r}const kr=i=>i;function Er(i,r,p,y){var f=(i&dr)!==0,g="both",B,P=r.inert,L=r.style.overflow,u,w;function O(){return Ze(()=>B??=p()(r,y?.()??{},{direction:g}))}var j={is_global:f,in(){r.inert=P,qt(r,"introstart"),u=ve(r,O(),w,1,()=>{qt(r,"introend"),u?.abort(),u=B=void 0,r.style.overflow=L})},out(v){r.inert=!0,qt(r,"outrostart"),w=ve(r,O(),u,0,()=>{qt(r,"outroend"),v?.()})},stop:()=>{u?.abort(),w?.abort()}},X=sr;if((X.nodes.t??=[]).push(j),hr){var F=f;if(!F){for(var h=X.parent;h&&(h.f&or)!==0;)for(;(h=h.parent)&&(h.f&cr)===0;);F=!h||(h.f&ur)!==0}F&&Je(()=>{Qe(()=>j.in())})}}function ve(i,r,p,y,f){var g=y===1;if(vr(r)){var B,P=!1;return ta(()=>{if(!P){var v=r({direction:g?"in":"out"});B=ve(i,v,p,y,f)}}),{abort:()=>{P=!0,B?.abort()},deactivate:()=>B.deactivate(),reset:()=>B.reset(),t:()=>B.t()}}if(p?.deactivate(),!r?.duration)return f(),{abort:St,deactivate:St,reset:St,t:()=>y};const{delay:L=0,css:u,tick:w,easing:O=kr}=r;var j=[];if(g&&p===void 0&&(w&&w(0,1),u)){var X=Xe(u(0,1));j.push(X,X)}var F=()=>1-y,h=i.animate(j,{duration:L,fill:"forwards"});return h.onfinish=()=>{h.cancel();var v=p?.t()??1-y;p?.abort();var k=y-v,R=r.duration*Math.abs(k),ht=[];if(R>0){var lt=!1;if(u)for(var N=Math.ceil(R/16.666666666666668),E=0;E<=N;E+=1){var T=v+k*O(E/N),x=Xe(u(T,1-T));ht.push(x),lt||=x.overflow==="hidden"}lt&&(i.style.overflow="hidden"),F=()=>{var G=h.currentTime;return v+k*O(G/R)},w&&_r(()=>{if(h.playState!=="running")return!1;var G=F();return w(G,1-G),!0})}h=i.animate(ht,{duration:R,fill:"forwards"}),h.onfinish=()=>{F=()=>y,w?.(y,1-y),f()}},{abort:()=>{h&&(h.cancel(),h.effect=null,h.onfinish=St)},deactivate:()=>{f=St},reset:()=>{y===0&&w?.(1,0)},t:()=>F()}}function Pr(i,r,p=r){var y=()=>{p(i.volume)};r()==null&&y(),ea(i,["volumechange"],y,!1),fe(()=>{var f=Number(r());f!==i.volume&&!isNaN(f)&&(i.volume=f)})}function Sr(i,r,p=r){var y=()=>{p(i.muted)};r()==null&&y(),ea(i,["volumechange"],y,!1),fe(()=>{var f=!!r();i.muted!==f&&(i.muted=f)})}function Ge(i,r){return i===r||i?.[fr]===r}function de(i={},r,p,y){return Je(()=>{var f,g;return fe(()=>{f=g,g=[],Qe(()=>{i!==p(...g)&&(r(i,...g),f&&Ge(p(...f),i)&&r(null,...f))})}),()=>{ta(()=>{g&&Ge(p(...g),i)&&r(null,...g)})}}),i}function Fr(i){const r=i-1;return r*r*r+1}function Mr(i,{delay:r=0,duration:p=400,easing:y=Fr,axis:f="y"}={}){const g=getComputedStyle(i),B=+g.opacity,P=f==="y"?"height":"width",L=parseFloat(g[P]),u=f==="y"?["top","bottom"]:["left","right"],w=u.map(k=>`${k[0].toUpperCase()}${k.slice(1)}`),O=parseFloat(g[`padding${w[0]}`]),j=parseFloat(g[`padding${w[1]}`]),X=parseFloat(g[`margin${w[0]}`]),F=parseFloat(g[`margin${w[1]}`]),h=parseFloat(g[`border${w[0]}Width`]),v=parseFloat(g[`border${w[1]}Width`]);return{delay:r,duration:p,easing:y,css:k=>`overflow: hidden;opacity: ${Math.min(k*20,1)*B};${P}: ${k*L}px;padding-${u[0]}: ${k*O}px;padding-${u[1]}: ${k*j}px;margin-${u[0]}: ${k*X}px;margin-${u[1]}: ${k*F}px;border-${u[0]}-width: ${k*h}px;border-${u[1]}-width: ${k*v}px;min-${P}: 0`}}var Tr=ot('<div class="fixed bottom-20 right-4 z-60 max-w-sm"><div class="bg-red-500 text-white px-4 py-3 rounded-lg shadow-lg flex items-center gap-3 animate-slide-up"><!> <span class="text-sm flex-1"> </span> <button class="text-white/80 hover:text-white transition-colors"><!></button></div></div>'),Cr=ot('<div class="flex space-x-0.5"><div class="w-0.5 h-3 bg-white rounded-full animate-pulse"></div> <div class="w-0.5 h-4 bg-white rounded-full animate-pulse" style="animation-delay: 150ms;"></div> <div class="w-0.5 h-2 bg-white rounded-full animate-pulse" style="animation-delay: 300ms;"></div></div>'),Ar=ot('<span class="text-sm text-(--content-meta)"></span>'),Ir=ot('<div role="button" tabindex="0"><div class="w-6 h-6 flex items-center justify-center"><!></div> <div class="w-10 h-10 rounded-lg overflow-hidden bg-(--btn-regular-bg) shrink-0"><img loading="lazy" class="w-full h-full object-cover"/></div> <div class="flex-1 min-w-0"><div> </div> <div> </div></div></div>'),jr=ot('<div class="playlist-panel float-panel fixed bottom-20 right-4 w-80 max-h-96 overflow-hidden z-50"><div class="playlist-header flex items-center justify-between p-4 border-b border-(--line-divider)"><h3 class="text-lg font-semibold text-90"> </h3> <button class="btn-plain w-8 h-8 rounded-lg"><!></button></div> <div class="playlist-content overflow-y-auto max-h-80 hide-scrollbar"></div></div>'),Dr=ot(`<!> <div><div role="button" tabindex="0"><!></div> <div><div class="flex items-center gap-3"><div class="cover-container relative w-12 h-12 rounded-full overflow-hidden cursor-pointer" role="button" tabindex="0"><img/> <div class="absolute inset-0 bg-black/20 flex items-center justify-center opacity-0 hover:opacity-100 transition-opacity"><!></div></div> <div class="flex-1 min-w-0 cursor-pointer" role="button" tabindex="0"><div class="text-sm font-medium text-90 truncate"> </div> <div class="text-xs text-50 truncate"> </div></div> <div class="flex items-center gap-1"><button class="btn-plain w-8 h-8 rounded-lg flex items-center justify-center"><!></button> <button class="btn-plain w-8 h-8 rounded-lg flex items-center justify-center"><!></button></div></div></div> <div><div class="flex items-center gap-4 mb-4"><div class="cover-container relative w-16 h-16 rounded-full overflow-hidden shrink-0"><img/></div> <div class="flex-1 min-w-0"><div class="song-title text-lg font-bold text-90 truncate mb-1"> </div> <div class="song-artist text-sm text-50 truncate"> </div> <div class="text-xs text-30 mt-1"> </div></div> <div class="flex items-center gap-1"><button class="btn-plain w-8 h-8 rounded-lg flex items-center justify-center"><!></button> <button><!></button></div></div> <div class="progress-section mb-4"><div class="progress-bar flex-1 h-2 bg-(--btn-regular-bg) rounded-full cursor-pointer" role="slider" tabindex="0" aria-valuemin="0" aria-valuemax="100"><div class="h-full bg-(--primary) rounded-full transition-all duration-100"></div></div></div> <div class="controls flex items-center justify-center gap-2 mb-4"><button><!></button> <button class="btn-plain w-10 h-10 rounded-lg"><!></button> <button><!></button> <button class="btn-plain w-10 h-10 rounded-lg"><!></button> <button><!></button></div> <div class="bottom-controls flex items-center gap-2"><button class="btn-plain w-8 h-8 rounded-lg"><!></button> <div class="flex-1 h-2 bg-(--btn-regular-bg) rounded-full cursor-pointer touch-none" role="slider" tabindex="0" aria-valuemin="0" aria-valuemax="100"><div></div></div> <button class="btn-plain w-8 h-8 rounded-lg flex items-center justify-center"><!></button></div></div> <!></div> <style>.orb-player {
	position: relative;
	backdrop-filter: blur(10px);
	-webkit-backdrop-filter: blur(10px);
}
.orb-player::before {
	content: '';
	position: absolute;
	inset: -0.125rem;
	background: linear-gradient(45deg, var(--primary), transparent, var(--primary));
	border-radius: 50%;
	z-index: -1;
	opacity: 0;
	transition: opacity 0.3s ease;
}
.orb-player:hover::before {
	opacity: 0.3;
	animation: rotate 2s linear infinite;
}
.orb-player .animate-pulse {
	animation: musicWave 1.5s ease-in-out infinite;
}
@keyframes rotate {
	from { transform: rotate(0deg); }
	to { transform: rotate(360deg); }
}
@keyframes musicWave {
	0%, 100% { transform: scaleY(0.5); }
	50% { transform: scaleY(1); }
}
.music-player.hidden-mode {
	width: 3rem;
	height: 3rem;
}
.music-player {
    max-width: 20rem;
    user-select: none;
}
.mini-player {
    width: 17.5rem;
    position: absolute;
    bottom: 0;
    right: 0;
    /*left: 0;*/
}
.expanded-player {
    width: 20rem;
    position: absolute;
    bottom: 0;
    right: 0;
}
.animate-pulse {
    animation: pulse 2s cubic-bezier(0.4, 0, 0.6, 1) infinite;
}
@keyframes pulse {
    0%, 100% {
        opacity: 1;
	}
    50% {
        opacity: 0.5;
	}
}
.progress-section div:hover,
.bottom-controls > div:hover {
    transform: scaleY(1.2);
    transition: transform 0.2s ease;
}
@media (max-width: 768px) {
    .music-player {
        max-width: 280px !important;
        /*left: 0.5rem !important;*/
        bottom: 0.5rem !important;
        right: 0.5rem !important;
	}
    .mini-player {
        width: 280px;
    }
    .music-player.expanded {
        width: calc(100vw - 16px);
        max-width: none;
        /*left: 0.5rem !important;*/
        right: 0.5rem !important;
	}
    .playlist-panel {
        width: calc(100vw - 16px) !important;
        /*left: 0.5rem !important;*/
        right: 0.5rem !important;
        max-width: none;
	}
    .controls {
        gap: 8px;
	}
    .controls button {
        width: 36px;
        height: 36px;
	}
    .controls button:nth-child(3) {
        width: 44px;
        height: 44px;
	}
}
@media (max-width: 480px) {
    .music-player {
        max-width: 260px;
	}
    .song-title {
        font-size: 14px;
	}
    .song-artist {
        font-size: 12px;
	}
    .controls {
        gap: 6px;
        margin-bottom: 12px;
	}
    .controls button {
        width: 32px;
        height: 32px;
	}
    .controls button:nth-child(3) {
        width: 40px;
        height: 40px;
	}
    .playlist-item {
        padding: 8px 12px;
	}
    .playlist-item .w-10 {
        width: 32px;
        height: 32px;
	}
}
@keyframes slide-up {
    from {
        transform: translateY(100%);
        opacity: 0;
	}
    to {
        transform: translateY(0);
        opacity: 1;
	}
}
.animate-slide-up {
    animation: slide-up 0.3s ease-out;
}
@media (hover: none) and (pointer: coarse) {
    .music-player button,
    .playlist-item {
        min-height: 44px;
	}
    .progress-section > div,
    .bottom-controls > div:nth-child(2) {
        height: 12px;
	}
}
/* 自定义旋转动画，停止时保持当前位置 */
@keyframes spin-continuous {
    from {
        transform: rotate(0deg);
	}
    to {
        transform: rotate(360deg);
	}
}
.cover-container img {
    animation: spin-continuous 3s linear infinite;
    animation-play-state: paused;
}
.cover-container img.spinning {
    animation-play-state: running;
}
/* 让主题色按钮更有视觉反馈 */
button.bg-\\[var\\(--primary\\)\\] {
    box-shadow: 0 0 0 2px var(--primary);
	border: none;
}</style>`,1),Lr=ot('<audio preload="auto"></audio> <!>',1);function Kr(i,r){pr(r,!1);let p=Tt.mode,y=Tt.meting_api,f=Tt.id,g=Tt.server,B=Tt.type,P=M(!1),L=M(!1),u=M(!0),w=M(!1),O=M(0),j=M(0);const X="music-player-volume";let F=M(.7),h=M(!1),v=M(!1),k=M(!1),R=M(0),ht=M(""),lt=M(!1),N=M({title:I(A.unknownSong),artist:"",cover:"/favicon/favicon.ico",url:"",duration:0}),E=M([]),T=M(0),x=M(),G=M(),J=M();function ra(){try{if(typeof localStorage<"u"){const e=localStorage.getItem(X);e!==null&&!isNaN(parseFloat(e))&&s(F,parseFloat(e))}}catch(e){console.warn("Failed to load volume settings from localStorage:",e)}}function ia(){try{typeof localStorage<"u"&&localStorage.setItem(X,t(F).toString())}catch(e){console.warn("Failed to save volume settings to localStorage:",e)}}async function na(){s(v,!0);const e=y.replace(":server",g).replace(":type",B).replace(":id",f).replace(":auth","").replace(":r",Date.now().toString());try{const _=await fetch(e,{signal:AbortSignal.timeout(1e4)});if(!_.ok)throw new Error("meting api error");const Q=await _.json();if(s(E,Q.map(Y=>{let bt=Y.name??Y.title??I(A.unknownSong),Nt=Y.artist??Y.author??I(A.unknownArtist),V=Y.duration??0;return V>1e4&&(V=Math.floor(V/1e3)),(!Number.isFinite(V)||V<=0)&&(V=0),{id:Y.id,title:bt,artist:Nt,cover:Y.pic??"",url:Y.url??"",duration:V}})),!t(E).length)throw new Error("Empty playlist");pe(t(E)[0]),s(v,!1)}catch{s(u,!0),Gt(I(A.musicPlayerErrorPlaylist)),s(v,!1)}}function Ut(){!t(x)||!t(N).url||(t(P)?t(x).pause():t(x).play().catch(()=>{}))}function Ct(){s(L,!t(L)),t(L)&&(s(w,!1),s(u,!1))}function At(){s(u,!t(u)),!t(u)&&p==="meting"&&!t(E).length&&!t(v)&&(s(v,!0),na()),t(u)&&(s(L,!1),s(w,!1))}function me(){s(w,!t(w))}function la(){s(k,!t(k)),t(k)&&s(R,0)}function sa(){s(R,(t(R)+1)%3),t(R)!==0&&s(k,!1)}function oa(){if(t(E).length<=1)return;const e=t(T)>0?t(T)-1:t(E).length-1;It(e)}function Ht(e=!0){if(t(E).length<=1)return;let _;if(t(k))do _=Math.floor(Math.random()*t(E).length);while(_===t(T)&&t(E).length>1);else _=t(T)<t(E).length-1?t(T)+1:0;It(_,e)}let Kt=!1;function It(e,_=!0){e<0||e>=t(E).length||(Kt=_,s(T,e),pe(t(E)[t(T)]))}function jt(e){return e.startsWith("http://")||e.startsWith("https://")||e.startsWith("/")?e:`/${e}`}function pe(e){e&&e.url!==t(N).url&&(s(N,{...e}),e.url?s(v,!0):s(v,!1))}let Xt=!1;function ca(){if(s(v,!1),t(x)?.duration&&t(x).duration>1&&(s(j,Math.floor(t(x).duration)),t(E)[t(T)]&&Mt(E,t(E)[t(T)].duration=t(j)),Mt(N,t(N).duration=t(j))),Kt||t(P)){const e=t(x).play();e!==void 0&&e.catch(_=>{console.warn("自动播放被拦截，等待用户交互:",_),Xt=!0,s(P,!1)})}}function ge(){if(Xt&&t(x)){const e=t(x).play();e!==void 0&&e.then(()=>{Xt=!1}).catch(()=>{})}}function ua(e){if(!t(N).url)return;s(v,!1),Gt(I(A.musicPlayerErrorSong));const _=t(P)||Kt;t(E).length>1?setTimeout(()=>Ht(_),1e3):Gt(I(A.musicPlayerErrorEmpty))}function da(){}function va(){t(R)===1?(Mt(x,t(x).currentTime=0),t(x).play().catch(()=>{})):t(R)===2||t(k)?Ht(!0):s(P,!1)}function Gt(e){s(ht,e),s(lt,!0),setTimeout(()=>{s(lt,!1)},3e3)}function fa(){s(lt,!1)}function ma(e){if(!t(x)||!t(G))return;const _=t(G).getBoundingClientRect(),Y=(e.clientX-_.left)/_.width*t(j);Mt(x,t(x).currentTime=Y),s(O,Y)}let Dt=M(!1),Lt=!1,Jt=null,ct=null;function pa(e){t(J)&&(e.preventDefault(),Lt=!0,t(J).setPointerCapture(e.pointerId),Jt=t(J).getBoundingClientRect(),he(e.clientX))}function ga(e){Lt&&(e.preventDefault(),s(Dt,!0),!ct&&(ct=requestAnimationFrame(()=>{he(e.clientX),ct=null})))}function ha(e){Lt&&(Lt=!1,s(Dt,!1),Jt=null,t(J)&&t(J).releasePointerCapture(e.pointerId),ct&&(cancelAnimationFrame(ct),ct=null),ia())}function he(e){if(!t(x)||!t(J))return;const _=Jt||t(J).getBoundingClientRect(),Q=Math.max(0,Math.min(1,(e-_.left)/_.width));s(F,Q)}function be(){s(h,!t(h))}function ye(e){if(!Number.isFinite(e)||e<0)return"0:00";const _=Math.floor(e/60),Q=Math.floor(e%60);return`${_}:${Q.toString().padStart(2,"0")}`}const xe=["click","keydown","touchstart"];ir(()=>{ra(),xe.forEach(e=>{document.addEventListener(e,ge,{capture:!0})})}),nr(()=>{typeof document<"u"&&xe.forEach(e=>{document.removeEventListener(e,ge,{capture:!0})})}),lr();var _e=Lr();c("pointermove",Ue,ga),c("pointerup",Ue,ha);var U=nt(_e);de(U,e=>s(x,e),()=>t(x));var ba=d(U,2);{var ya=e=>{var _=Dr(),Q=nt(_);{var Y=a=>{var b=Tr(),S=l(b),D=l(S);m(D,{icon:"material-symbols:error",class:"text-xl shrink-0"});var z=d(D,2),o=l(z,!0);n(z);var Z=d(z,2),mt=l(Z);m(mt,{icon:"material-symbols:close",class:"text-lg"}),n(Z),n(S),n(b),Ft(()=>et(o,t(ht))),c("click",Z,fa),q(a,b)};$(Q,a=>{t(lt)&&a(Y)})}var bt=d(Q,2);let Nt;var V=l(bt);let we;var xa=l(V);{var _a=a=>{m(a,{icon:"material-symbols:progress-activity",class:"text-white text-lg"})},wa=a=>{var b=gt(),S=nt(b);{var D=o=>{var Z=Cr();q(o,Z)},z=o=>{m(o,{icon:"material-symbols:music-note",class:"text-white text-lg"})};$(S,o=>{t(P)?o(D):o(z,!1)},!0)}q(a,b)};$(xa,a=>{t(v)?a(_a):a(wa,!1)})}n(V);var zt=d(V,2);let ke;var Ee=l(zt),ut=l(Ee),Rt=l(ut);let Pe;var Se=d(Rt,2),ka=l(Se);{var Ea=a=>{m(a,{icon:"material-symbols:progress-activity",class:"text-white text-xl"})},Pa=a=>{var b=gt(),S=nt(b);{var D=o=>{m(o,{icon:"material-symbols:pause",class:"text-white text-xl"})},z=o=>{m(o,{icon:"material-symbols:play-arrow",class:"text-white text-xl"})};$(S,o=>{t(P)?o(D):o(z,!1)},!0)}q(a,b)};$(ka,a=>{t(v)?a(Ea):a(Pa,!1)})}n(Se),n(ut);var dt=d(ut,2),Qt=l(dt),Sa=l(Qt,!0);n(Qt);var Fe=d(Qt,2),Fa=l(Fe,!0);n(Fe),n(dt);var Me=d(dt,2),yt=l(Me),Ma=l(yt);m(Ma,{icon:"material-symbols:visibility-off",class:"text-lg"}),n(yt);var Zt=d(yt,2),Ta=l(Zt);m(Ta,{icon:"material-symbols:expand-less",class:"text-lg"}),n(Zt),n(Me),n(Ee),n(zt);var Vt=d(zt,2);let Te;var te=l(Vt),ee=l(te),ae=l(ee);let Ce;n(ee);var re=d(ee,2),ie=l(re),Ca=l(ie,!0);n(ie);var ne=d(ie,2),Aa=l(ne,!0);n(ne);var Ae=d(ne,2),Ia=l(Ae);n(Ae),n(re);var Ie=d(re,2),xt=l(Ie),ja=l(xt);m(ja,{icon:"material-symbols:visibility-off",class:"text-lg"}),n(xt);var _t=d(xt,2);let je;var Da=l(_t);m(Da,{icon:"material-symbols:queue-music",class:"text-lg"}),n(_t),n(Ie),n(te);var le=d(te,2),st=l(le),La=l(st);n(st),de(st,a=>s(G,a),()=>t(G)),n(le);var se=d(le,2),vt=l(se);let De;var Na=l(vt);m(Na,{icon:"material-symbols:shuffle",class:"text-lg"}),n(vt);var wt=d(vt,2),za=l(wt);m(za,{icon:"material-symbols:skip-previous",class:"text-xl"}),n(wt);var ft=d(wt,2);let Le;var Ra=l(ft);{var Va=a=>{m(a,{icon:"material-symbols:progress-activity",class:"text-xl"})},$a=a=>{var b=gt(),S=nt(b);{var D=o=>{m(o,{icon:"material-symbols:pause",class:"text-xl"})},z=o=>{m(o,{icon:"material-symbols:play-arrow",class:"text-xl"})};$(S,o=>{t(P)?o(D):o(z,!1)},!0)}q(a,b)};$(Ra,a=>{t(v)?a(Va):a($a,!1)})}n(ft);var kt=d(ft,2),Ba=l(kt);m(Ba,{icon:"material-symbols:skip-next",class:"text-xl"}),n(kt);var $t=d(kt,2);let Ne;var Oa=l($t);{var Wa=a=>{m(a,{icon:"material-symbols:repeat-one",class:"text-lg"})},Ya=a=>{var b=gt(),S=nt(b);{var D=o=>{m(o,{icon:"material-symbols:repeat",class:"text-lg"})},z=o=>{m(o,{icon:"material-symbols:repeat",class:"text-lg opacity-50"})};$(S,o=>{t(R)===2?o(D):o(z,!1)},!0)}q(a,b)};$(Oa,a=>{t(R)===1?a(Wa):a(Ya,!1)})}n($t),n(se);var ze=d(se,2),Bt=l(ze),qa=l(Bt);{var Ua=a=>{m(a,{icon:"material-symbols:volume-off",class:"text-lg"})},Ha=a=>{var b=gt(),S=nt(b);{var D=o=>{m(o,{icon:"material-symbols:volume-down",class:"text-lg"})},z=o=>{m(o,{icon:"material-symbols:volume-up",class:"text-lg"})};$(S,o=>{t(F)<.5?o(D):o(z,!1)},!0)}q(a,b)};$(qa,a=>{t(h)||t(F)===0?a(Ua):a(Ha,!1)})}n(Bt);var rt=d(Bt,2),Re=l(rt);let Ve;n(rt),de(rt,a=>s(J,a),()=>t(J));var Ot=d(rt,2),Ka=l(Ot);m(Ka,{icon:"material-symbols:expand-more",class:"text-lg"}),n(Ot),n(ze),n(Vt);var Xa=d(Vt,2);{var Ga=a=>{var b=jr(),S=l(b),D=l(S),z=l(D,!0);n(D);var o=d(D,2),Z=l(o);m(Z,{icon:"material-symbols:close",class:"text-lg"}),n(o),n(S);var mt=d(S,2);br(mt,5,()=>t(E),yr,(Et,it,H)=>{var tt=Ir();let Wt;var Pt=l(tt),oe=l(Pt);{var Ja=K=>{m(K,{icon:"material-symbols:graphic-eq",class:"text-(--primary) animate-pulse"})},Qa=K=>{var Ye=gt(),er=nt(Ye);{var ar=pt=>{m(pt,{icon:"material-symbols:pause",class:"text-(--primary)"})},rr=pt=>{var qe=Ar();qe.textContent=H+1,q(pt,qe)};$(er,pt=>{H===t(T)?pt(ar):pt(rr,!1)},!0)}q(K,Ye)};$(oe,K=>{H===t(T)&&t(P)?K(Ja):K(Qa,!1)})}n(Pt);var ce=d(Pt,2),$e=l(ce);n(ce);var Be=d(ce,2),Yt=l(Be);let Oe;var Za=l(Yt,!0);n(Yt);var ue=d(Yt,2);let We;var tr=l(ue,!0);n(ue),n(Be),n(tt),Ft(K=>{Wt=W(tt,1,"playlist-item flex items-center gap-3 p-3 hover:bg-(--btn-plain-bg-hover) cursor-pointer transition-colors",null,Wt,{"bg-[var(--btn-plain-bg)]":H===t(T),"text-[var(--primary)]":H===t(T)}),C(tt,"aria-label",`播放 ${t(it).title??""} - ${t(it).artist??""}`),C($e,"src",K),C($e,"alt",t(it).title),Oe=W(Yt,1,"font-medium truncate",null,Oe,{"text-[var(--primary)]":H===t(T),"text-90":H!==t(T)}),et(Za,t(it).title),We=W(ue,1,"text-sm text-(--content-meta) truncate",null,We,{"text-[var(--primary)]":H===t(T)}),et(tr,t(it).artist)},[()=>jt(t(it).cover)]),c("click",tt,()=>It(H)),c("keydown",tt,K=>{(K.key==="Enter"||K.key===" ")&&(K.preventDefault(),It(H))}),q(Et,tt)}),n(mt),n(b),Ft(Et=>et(z,Et),[()=>I(A.musicPlayerPlaylist)]),c("click",o,me),Er(3,b,()=>Mr,()=>({duration:300,axis:"y"})),q(a,b)};$(Xa,a=>{t(w)&&a(Ga)})}n(bt),gr(2),Ft((a,b,S,D,z,o,Z,mt,Et,it,H,tt,Wt,Pt,oe)=>{Nt=W(bt,1,"music-player fixed bottom-4 right-4 z-50 transition-all duration-300 ease-in-out",null,Nt,{expanded:t(L),"hidden-mode":t(u)}),we=W(V,1,"orb-player w-12 h-12 bg-(--primary) rounded-full shadow-lg cursor-pointer transition-all duration-500 ease-in-out flex items-center justify-center hover:scale-110 active:scale-95",null,we,{"opacity-0":!t(u),"scale-0":!t(u),"pointer-events-none":!t(u)}),C(V,"aria-label",a),ke=W(zt,1,"mini-player card-base bg-(--float-panel-bg) shadow-xl rounded-2xl p-3 transition-all duration-500 ease-in-out",null,ke,{"opacity-0":t(L)||t(u),"scale-95":t(L)||t(u),"pointer-events-none":t(L)||t(u)}),C(ut,"aria-label",b),C(Rt,"src",S),C(Rt,"alt",D),Pe=W(Rt,1,"w-full h-full object-cover transition-transform duration-300",null,Pe,{spinning:t(P)&&!t(v),"animate-pulse":t(v)}),C(dt,"aria-label",z),et(Sa,t(N).title),et(Fa,t(N).artist),C(yt,"title",o),Te=W(Vt,1,"expanded-player card-base bg-(--float-panel-bg) shadow-xl rounded-2xl p-4 transition-all duration-500 ease-in-out",null,Te,{"opacity-0":!t(L),"scale-95":!t(L),"pointer-events-none":!t(L)}),C(ae,"src",Z),C(ae,"alt",mt),Ce=W(ae,1,"w-full h-full object-cover transition-transform duration-300",null,Ce,{spinning:t(P)&&!t(v),"animate-pulse":t(v)}),et(Ca,t(N).title),et(Aa,t(N).artist),et(Ia,`${Et??""} / ${it??""}`),C(xt,"title",H),je=W(_t,1,"btn-plain w-8 h-8 rounded-lg flex items-center justify-center",null,je,{"text-[var(--primary)]":t(w)}),C(_t,"title",tt),C(st,"aria-label",Wt),C(st,"aria-valuenow",t(j)>0?t(O)/t(j)*100:0),He(La,`width: ${t(j)>0?t(O)/t(j)*100:0}%`),De=W(vt,1,"w-10 h-10 rounded-lg",null,De,{"btn-regular":t(k),"btn-plain":!t(k)}),vt.disabled=t(E).length<=1,wt.disabled=t(E).length<=1,Le=W(ft,1,"btn-regular w-12 h-12 rounded-full",null,Le,{"opacity-50":t(v)}),ft.disabled=t(v),kt.disabled=t(E).length<=1,Ne=W($t,1,"w-10 h-10 rounded-lg",null,Ne,{"btn-regular":t(R)>0,"btn-plain":t(R)===0}),C(rt,"aria-label",Pt),C(rt,"aria-valuenow",t(F)*100),Ve=W(Re,1,"h-full bg-(--primary) rounded-full transition-all",null,Ve,{"duration-100":!t(Dt),"duration-0":t(Dt)}),He(Re,`width: ${t(F)*100}%`),C(Ot,"title",oe)},[()=>I(A.musicPlayerShow),()=>t(P)?I(A.musicPlayerPause):I(A.musicPlayerPlay),()=>jt(t(N).cover||"/favicon/favicon.ico"),()=>I(A.musicPlayerCover),()=>I(A.musicPlayerExpand),()=>I(A.musicPlayerHide),()=>jt(t(N).cover||"/favicon/favicon.ico"),()=>I(A.musicPlayerCover),()=>ye(t(O)),()=>ye(t(j)),()=>I(A.musicPlayerHide),()=>I(A.musicPlayerPlaylist),()=>I(A.musicPlayerProgress),()=>I(A.musicPlayerVolume),()=>I(A.musicPlayerCollapse)]),c("click",V,At),c("keydown",V,a=>{(a.key==="Enter"||a.key===" ")&&(a.preventDefault(),At())}),c("click",ut,Ut),c("keydown",ut,a=>{(a.key==="Enter"||a.key===" ")&&(a.preventDefault(),Ut())}),c("click",dt,Ct),c("keydown",dt,a=>{(a.key==="Enter"||a.key===" ")&&(a.preventDefault(),Ct())}),c("click",yt,Ke(At)),c("click",Zt,Ke(Ct)),c("click",xt,At),c("click",_t,me),c("click",st,ma),c("keydown",st,a=>{if(a.key==="Enter"||a.key===" "){a.preventDefault();const S=.5*t(j);t(x)&&(Mt(x,t(x).currentTime=S),s(O,S))}}),c("click",vt,la),c("click",wt,oa),c("click",ft,Ut),c("click",kt,()=>Ht()),c("click",$t,sa),c("click",Bt,be),c("pointerdown",rt,pa),c("keydown",rt,a=>{(a.key==="Enter"||a.key===" ")&&(a.preventDefault(),a.key==="Enter"&&be())}),c("click",Ot,Ct),q(e,_)};$(ba,e=>{e(ya)})}Ft(e=>C(U,"src",e),[()=>t(N).url?jt(t(N).url):void 0]),Pr(U,()=>t(F),e=>s(F,e)),Sr(U,()=>t(h),e=>s(h,e)),c("play",U,()=>s(P,!0)),c("pause",U,()=>s(P,!1)),c("timeupdate",U,()=>s(O,t(x).currentTime)),c("ended",U,va),c("error",U,ua),c("loadeddata",U,ca),c("loadstart",U,da),q(i,_e),mr()}export{Kr as default};
