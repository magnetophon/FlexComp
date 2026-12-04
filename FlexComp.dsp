declare name "FlexComp";
declare version "0.1";
declare author "Bart Brouns";
declare license "AGPL-3.0-only";
declare copyright "2025 - 2025, Bart Brouns";


import("stdfaust.lib");
import("./log_remap.lib");
ds = library("./ds.lib");

USE_OVERSAMPLING = 1;

// TODO: mu - tilt - antimu - antitilt
// TODO:
// - make sens not just speed up, but also slow down
// - add leveler as pre gain and reverse post gain?
// - use this shape: https://www.desmos.com/calculator/2hxvf9q194

f0 = hslider("freq[scale:log]", 35, 35, 10000, 0.1);
// Lower bandlimit in Hz
bw3 = 0.7*ma.SR/2.0-f0;
// Bandwidth in Hz, 3rd order case
up_down_tilt(tilt, x) = x:fi.highpass(1, f0):fi.spectral_tilt(3, f0, bw3, tilt);
tilt = hslider("tilt", 0, 0, 1, 0.01);


process = FlexComp(si.bus(2));

FlexComp(ins) =
  ins<:
  (((((   compression_gain_db(thresh,detectorAtt,detectorRel,knee,sidechainHP, link, attCF,attSens,relMinCF, relMaxCF, relAdaptiveAmount , relPower, attMeter, relMeter, gcMeter,
                              si.bus(N))
          : par(i, N,
                GRmeter
                + drive
                :ba.db2linear)
      ), si.bus(N))
     : limiter(limGRmeter,groupMult(N))
     : ro.interleave(N,2)
     : par(i, N,
           upSample(upFactor,isaturator(upFactor))
           // upSample(upFactor,saturator)
           * ba.db2linear(-drive + makeup)
           * dryWet))

    // : ro.crossnn(N)
    // : groupDiv(N)
   )
   // Note that the antialiasing functions introduce a delay in the path,
   // one "oversampled" sample delay for second-order functions.
   // Another sample of latency for the limiter
  , (si.bus(N):par(i, N,
                   _@2:lp:lp
                          // mem:upSample(upFactor,mem)
                   *(1-dryWet)))
  )
  : groupAdd(N)
  : par(i, N, outputMeter)
with {
  N= outputs(ins);
  lp = _<:select2(up,_,fi.lowpass6e(19000)):>_;  // 19 kHz at the inner rate 
  up = upFactor>1;
};
// TODO: generalize:
groupMult(N) = ro.interleave(N,2) : par(i,N,*);
groupDiv(N) = ro.interleave(N,2) : par(i,N,/);
groupAdd(N) = ro.interleave(N,2) : par(i,N,+);


minAttack = 0.00042;
maxCF = 20000;
minCF = 0.001;
maxRelCF = 80;
fps  = 15;
//hslider("FPS", 15, 5, 240, 1);
maxHold = 192000/fps;
meter_hold = ma.SR/fps; // assume 15 FPS
// use hold for meters, so we don't miss anything at low frame rate
useHold = 1;

thresh =
  gainComputerGroup(paramsGroup(
                       hslider("[0]threshold [style:knob][unit:dB]", -20, -42, 12, 0.1)
                     )):si.smoo;

strength =
  gainComputerGroup(paramsGroup(
                       hslider("[1] strength [style:knob][scale:log]", 1, 0.01, 5, 0.001)
                     )):si.smoo;

knee =
  gainComputerGroup(paramsGroup(
                       hslider("[3]knee [style:knob][unit:dB]", 12, 0, 42, 0.1)
                     )):si.smoo;

link =
  gainComputerGroup(paramsGroup(
                       hslider("[%index] link [style:knob]", default, minX, maxX, stepsize)
                     ))
with {
  index = 4;
  default = 0.5;
  minX = 0;
  maxX = 1;
  stepsize =  0.001;
};


auto_makeup = -6.6 - (3/4) * thresh;
makeup =
  makeupKnob*manualMakeUp
  + auto_makeup * (1-manualMakeUp);

detectorAtt =
  detectorGroup(paramsGroup(
                   hslider("[%index] Attack  [scale:log][style:knob]", default, minX, maxX, stepsize)
                 ))
  - minX
with {
  index = 1;
  default = minAttack;
  minX = minAttack;
  maxX = 0.042;
  stepsize = minAttack;
};

detectorRel =
  detectorGroup(paramsGroup(
                   hslider("[%index] Release [scale:log][style:knob]", default, minX, maxX, stepsize)
                 ))
with {
  index = 2;
  default = 0.013;
  minX = minAttack;
  maxX = 1;
  stepsize = minAttack;
};

limThresh =
  drive -makeup +
  limiterGroup(paramsGroup(
                  hslider("[0] lim thresh[unit:dB][style:knob]", -1, -42, 12, 0.1)));
limRel =
  limiterGroup(paramsGroup(
                  hslider("[1] lim rel [scale:log][unit:s][style:knob]", 0.13, 0.001, 1, 0.001)));
limKnee =
  limiterGroup(paramsGroup(
                  hslider("[2] lim knee[unit:dB][style:knob]", 1, 0, 42, 0.1)));

limLink =
  limiterGroup(paramsGroup(
                  hslider("[%index] link [style:knob]", 0, 0, 1, 0.001)
                ))
with {
  index = 4;
  default = 0.5;
  minX = 0;
  maxX = 1;
  stepsize =  0.001;
};
drive =
  outputGroup(paramsGroup(
                 hslider("[%index] Drive [style:knob][unit:dB]",
                         default, minX, maxX, stepsize)))
  :si.smoo
   - thresh
with {
  index = 0;
  default = -8.4;
  minX = -60;
  maxX = 30;
  stepsize = 0.1;
};
antiLim =
  outputGroup(paramsGroup(
                 hslider("[%index] anti lim [style:knob]",
                         default, minX, maxX, stepsize))) :si.smoo
with {
  index = 1;
  default = 0;
  minX = 0;
  maxX = 1;
  stepsize = 0.001;
};
saturatorMix =
  outputGroup(paramsGroup(
                 hslider("[%index] saturator mix [style:knob]",
                         default, minX, maxX, stepsize))) :si.smoo
with {
  index = 2;
  default = 0.42;
  minX = 0;
  maxX = 1;
  stepsize = 0.001;
};

upFactor = upFactorRaw(USE_OVERSAMPLING)
with {
  upFactorRaw(0) = 1;
  upFactorRaw(1) =
    outputGroup(paramsGroup(
                   pow(2, hslider("[%index] oversampling [style:knob]",
                                  default, minX, maxX, stepsize))) :int);
  index = 3;
  default = 0;
  minX = 0;
  maxX = 2;
  stepsize = 1;
};
manualMakeUp =
  outputGroup(paramsGroup(
                 checkbox("[4]manual makeup"))):si.smoo;

makeupKnob =
  outputGroup(paramsGroup(
                 hslider("[5]makeup [style:knob][unit:dB]", 0, -30, 30 , 0.1))):si.smoo;

dryWet =
  outputGroup(paramsGroup(
                 hslider("[6]dry/wet [style:knob]", 1, 0, 1 , 0.001)))
  :si.smoo
   * (1-bypass);

bypass =
  outputGroup(paramsGroup(
                 checkbox("[7]bypass"))):si.smoo;

compression_gain_db(thresh,att,rel,knee,sidechainHP, link, attCF,attSens,relMinCF, relMaxCF, relAdaptiveAmount , relPower, attMeter, relMeter, gcMeter,ins) =
  (ins)
  : par(i, N,
        detector(sidechainHP,att,rel)
        : ba.linear2db
        : detectorMeterDB
        : gain_computer(1,thresh,knee)
       )
    <: (si.bus(N),(ba.parallelMin(N) <: si.bus(N))) : ro.interleave(N,2) : par(i,N,(it.interpolate_linear(link)))
  : par(i, N,
        gcMeter
        : ds.dynamicAttackRelease(attMinCF, attMaxCF, attAdaptiveAmount, attPower,relMinCF, relMaxCF, relAdaptiveAmount, relPower, attMeter, relMeter)*strength)
with {
  N = outputs(ins);
};

gain_computer(strength,thresh,knee,level) =
  select3((level>(thresh-(knee/2)))+(level>(thresh+(knee/2))),
          0,
          ((level-thresh+(knee/2)) : pow(2)/(2*max(ma.EPSILON,knee))),
          (level-thresh))
  : max(0)*-strength;

holdMinMeter(0,meter) = meter;
holdMinMeter(1,meter) =
  attach(_<:(_,(ba.slidingMin(meter_hold,maxHold):meter)));
holdMaxMeter(0,meter) = meter;
holdMaxMeter(1,meter) =
  attach(_<:(_,(ba.slidingMax(meter_hold,maxHold):meter)));

GRmeter =
  holdMinMeter(useHold,
               hbargraph("GR [unit:dB]", -48, 0));

detectorMeterDB =
  detectorGroup(metersGroup(
                   holdMaxMeter(useHold,
                                hbargraph("[1] detector [unit:dB]", -60, 0)
                               )));

gcMeter =
  gainComputerGroup(metersGroup(
                       holdMinMeter(useHold,
                                    hbargraph("[1] gain Computer [unit:dB]", -42, 0))));
attMeter =
  attGroup(metersGroup(
              holdMaxMeter(useHold,
                           hbargraph("[0] attack speed [unit:Hz]", 0, 1))));
relMeter =
  relGroup(metersGroup(
              holdMinMeter(useHold,
                           hbargraph("[1] release speed [unit:Hz]", 0, 1))));
limGRmeter =
  limiterGroup(metersGroup(
                  holdMinMeter(useHold,
                               hbargraph("[0] lim GR [unit:dB]", -42, 0))));
outputMeter =
  outputGroup(metersGroup(
                 holdMaxMeter(useHold,
                              attach(_<:(_,(ba.linear2db:hbargraph("[1] output [unit:dB]", -60, 0))))
                             )));
attCF =
  attGroup(paramsGroup(
              hslider("[%index] att CF [scale:log][style:knob]", default, minX, maxX, stepsize)
            ))
with {
  index = 2;
  default = 0.013;
  minX = minCF;
  maxX = maxCF;
  stepsize =  0.001;
};

attSens =
  attGroup(paramsGroup(

              hslider("[%index] att sens [scale:log][style:knob]", default, minX, maxX, stepsize)
              -offset
            ))
  * 0.04
with {
  index = 3;
  default = 0.303;
  offset = 0.0001;
  minX = offset;
  maxX = 1;
  stepsize =  0.001;
};

attMinCF =
  attGroup(paramsGroup(
              hslider("[%index] min att speed [scale:log][style:knob]", default, minX, maxX, stepsize)
            )
          )
with {
  index = 4;
  default = 13;
  minX = 0.42;
  maxX = maxCF;
  stepsize =  0.001;
};
attMaxCF =
  attGroup(paramsGroup(
              hslider("[%index] max att speed [scale:log][style:knob]", default, minX, maxX, stepsize)
            ))
with {
  index = 5;
  default = 1300;
  minX = 13;
  maxX = maxCF;
  stepsize =  0.001;
};


attAdaptiveAmount =
  attGroup(paramsGroup(
              hslider("[%index] att adaptive amount [scale:log][style:knob]", default, minX, maxX, stepsize)
            ))
with {
  index = 6;
  default = 0.013;
  minX = 0.001;
  maxX = 100;
  stepsize =  0.001;
};

attPower =
  attGroup(paramsGroup(
              1/hslider("[%index] att power [scale:log][style:knob]", default, minX, maxX, stepsize)
            ))
with {
  index = 7;
  default = 0.69;
  minX = 0.001;
  maxX = 10;
  stepsize =  0.001;
};
relMinCF =
  relGroup(paramsGroup(
              hslider("[%index] min rel speed [scale:log][style:knob]", 0.42, 0.001, 13, 0.001)
            )
          )
with {
  index = 4;
  default = 0.42;
  minX = 0.001;
  maxX = 4000;
  stepsize =  0.001;
};
relMaxCF =
  relGroup(paramsGroup(
              hslider("[%index] max rel speed [scale:log][style:knob]", 4.2, 0.01, 42, 0.001)
            ))
with {
  index = 5;
  default = 1;
  minX = 0.1;
  maxX = maxRelCF;
  stepsize =  1;
};


relAdaptiveAmount =
  relGroup(paramsGroup(
              hslider("[%index] rel adaptive amount [scale:log][style:knob]", default, minX, maxX, stepsize)
            ))
with {
  index = 6;
  default = 0.069;
  minX = 0.001;
  maxX = 100;
  stepsize =  0.001;
};

relPower =
  relGroup(paramsGroup(
              1/hslider("[%index] rel power [scale:log][style:knob]", default, minX, maxX, stepsize)
            ))
with {
  index = 7;
  default = 1;
  minX = 0.001;
  maxX = 10;
  stepsize =  0.001;
};

sidechainHP =
  detectorGroup(paramsGroup(
                   hslider("[%index] sidechain HP [scale:log][style:knob]", default, minX, maxX, stepsize)
                 ))
with {
  index = 8;
  default = 157;
  minX = 20;
  maxX = 3000;
  stepsize =  1;
};


limiter(meter,ins) =
  ins
  : si.bus(N)
    <:(limGRdB(si.bus(N)),(par(i, N, _')))
  :((si.bus(N)<:(si.bus(N),par(i, N, ba.db2linear))), si.bus(N))
  : ( si.bus(N) , groupMult(N))
with {
  limGRdB(ins) =
    ins
    : par(i, N,
          abs
          : ba.linear2db
          : gain_computer(1,limThresh,limKnee))

      <: (si.bus(N),(ba.parallelMin(N) <: si.bus(N))) : ro.interleave(N,2) : par(i,N,(it.interpolate_linear(limLink)))
    : par(i, N,
          lookAhead
          : smootherARorder(maxOrder,orderRel, orderAtt, limRel, 0)
          : meter
         );
  N = outputs(ins);
  lookAhead(x) = min(x*0.5 ,x');
  maxOrder = 4;
  orderAtt =
    orderRel;
  // hslider("order att", 4, 1, maxOrder, 1);
  orderRel =
    maxOrder;
  // hslider("order rel", 8, 1, maxOrder, 1);

  smootherARorder(maxOrder,orderAtt, orderRel, att, rel, xx) =
    xx : seq(i, maxOrder, loop(i) ~ _)
  with {
    loop(i,fb, x) = coeff(i) * fb + (1.0 - coeff(i)) * x
    with {
    cutoffCorrection(order) = 1.0 / sqrt(pow(2.0, 1.0 / order) - 1.0);
    coeff(i) =
      ba.if(x > fb, attCoeff(i), relCoeff(i) );
    attCoeff(i) =
      exp(-TWOPIT * cutoffCorrection(orderAtt) / max(ma.EPSILON, att))
      * (i<orderAtt);
    relCoeff(i) =
      exp(-TWOPIT * cutoffCorrection(orderRel) / max(ma.EPSILON, rel))
      * (i<orderRel);
    TWOPIT = 2 * ma.PI * ma.T;
  };
  };

};


detector(sidechainHP,att,rel) =
  fi.highpass(1,sidechainHP)
  : an.amp_follower_ar(0,rel)
  : si.onePoleSwitching(att, 0);

isaturator(factor,GRdB,x) =
  (x
   // The second order antialiasing functions introduce a one-sample delay in the path
   // "factor" samples in the oversampled domain, corresponds to one sample in the regular domain
   : aa.softclipQuadratic2*saturatorMix*0.5*antiLimGR
     // so together with the @(factor-1), this equals 1 sample in the regular domain
   : fi.svf.bell(HSfreq,HSq,HSgain))@(factor-1)
  + (x@factor)*(1-saturatorMix)
with {
  antiLimGR = ba.db2linear(GRdB*(0-antiLim));
};

saturator(GRdB,x) =
  x
  : aa.softclipQuadratic2*saturatorMix*0.5*antiLimGR
  :fi.svf.bell(HSfreq,HSq,HSgain)
   // The second order antialiasing functions introduce a one-sample delay in the path
   + x'*(1-saturatorMix) with {
  antiLimGR = ba.db2linear(GRdB*(0-antiLim));
};


HSfreq = 20000;
HSq = 0.343;
HSgain =
  9*(upFactor==1);
// 9*pow(saturatorMix,1-saturatorMix);

upSample(factor,proc) = upSampleRaw(USE_OVERSAMPLING) with {
  upSampleRaw(0) = proc;
  upSampleRaw(1) = (factor, si.bus(Nin)) : upsampling(par(i, Nin, *(factor) : lp) : proc : par(i, Nout, lp));
  SRraw = fconstant(int fSamplingFreq, <math.h>);
  lp = _<:select2(up,_,fi.lowpass6e(19000 * ma.SR / SRraw)):>_;  // 19 kHz at the inner rate 
  up = factor>1;
  Nin = inputs(proc);
  Nout = outputs(proc);
};



mainGroup(x) = vgroup("[0]",x);
inputGroup(x) = mainGroup(hgroup("[0] input", x));
smootherGroup(x) = mainGroup(hgroup("[1] smoother", x));
outGroup(x) = mainGroup(hgroup("[2] output", x));

detectorGroup(x) = inputGroup(vgroup("[0]detector", x));
gainComputerGroup(x) = inputGroup(vgroup("[1]gain computer", x));
attGroup(x) = smootherGroup(vgroup("[2]attack", x));
relGroup(x) = smootherGroup(vgroup("[3]release", x));
limiterGroup(x) = outGroup(vgroup("[4]limiter", x));
outputGroup(x) = outGroup(vgroup("[5]output", x));

paramsGroup(x) = hgroup("[0]", x);
metersGroup(x) = vgroup("[1]", x);
