declare name "FlexComp";
declare version "0.1";
declare author "Bart Brouns";
declare license "AGPL-3.0-only";
declare copyright "2025 - 2025, Bart Brouns";


// TODO: mu - tilt - antimu - antitilt


import("stdfaust.lib");

import("./log_remap.lib");
ds = library("./ds.lib");

// TODO:
// - make sens not just speed up, but also slow down
// - add leveler as pre gain and reverse post gain?

process =
    FlexComp,FlexComp;

FlexComp(x) =
    compression_gain_db(1,thresh,att,rel,12,sidechainCF,x)

    : GRmeter
      + makeup
      // + drive
    :ba.db2linear*x

     // : saturator
     // * ba.db2linear(-drive*0.9)
     // : fi.lowpass6e(4000)
     // : aa.softclipQuadratic2

     * 0.25

     // : fi.lowpass6e(4000)
;

minAttack = 0.00042;
maxCF = 20000;
minCF = 0.001;
maxRelCF = 80;

thresh = -12 * (1+Dyn*2);
makeup = 6+18*Dyn;

Dyn =
    hgroup("[0]",
           hslider("[%index] Dyn [style:knob]",
                   default,
                   minX,
                   maxX,
                   stepsize
                  ))
    :si.smoo
with {
  index = 0;
  default = 0.5;
  minX = 0;
  maxX = 1;
  stepsize = 0.001;
};
att =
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

rel =
      detectorGroup(paramsGroup(
                       hslider("[%index] Release [scale:log][style:knob]", default, minX, maxX, stepsize)
                     ))
with {
  index = 2;
  default = 0.013;
  minX = minAttack;
  maxX = 0.1;
  stepsize = minAttack;
};

drive =
    hgroup("[1]",
           hslider("[%index] Drive [style:knob]",
                   default,
                   minX,
                   maxX,
                   stepsize
                  )
          )
    * 2.4
    :si.smoo
with {
  index = 3;
  default = 0;
  minX = 0;
  maxX = 11;
  stepsize = 0.001;
};
mix =
    hgroup("[1]",
           hslider("[%index] Mix [style:knob]",
                   default,
                   minX,
                   maxX,
                   stepsize
                  ))
    :si.smoo
with {
  index = 4;
  default = 0.5;
  minX = 0;
  maxX = 1;
  stepsize = 0.001;
};

compression_gain_db(strength,thresh,att,rel,knee,sidechainCF) =
    envelope(sidechainCF,att,rel)
    : ba.linear2db
    : detectorMeter
      // TODO:
      // : envelopeMeter
    : gain_computer(strength,thresh,knee)
    : ds.dynamicAttackRelease(attCF,attSens,relMinCF, relMaxCF, relAdaptiveAmount , relPower, attMeter, relMeter)

with {
  gain_computer(strength,thresh,knee,level) =
      select3((level>(thresh-(knee/2)))+(level>(thresh+(knee/2))),
              0,
              ((level-thresh+(knee/2)) : pow(2)/(2*max(ma.EPSILON,knee))),
              (level-thresh))
      : max(0)*-strength;
};

GRmeter = hbargraph("GR", -24, 0);
detectorMeter =
    detectorGroup(metersGroup(
                     hbargraph("detector", -60, 0)
                   ));
attMeter =
    attGroup(metersGroup(
                hbargraph("[0] speed", 0, 24000)));
relMeter =
    relGroup(metersGroup(
                hbargraph("[1] speed", 0, 1)));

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
  default = 0.42;
  minX = 0.001;
  maxX = 10;
  stepsize =  0.001;
};

sidechainCF =
    detectorGroup(paramsGroup(
                     hslider("[%index] sidechain CF [scale:log][style:knob]", default, minX, maxX, stepsize)
                   ))
with {
  index = 8;
  default = 240;
  minX = 20;
  maxX = 3000;
  stepsize =  1;
};




envelope(sidechainCF,att,rel,x) =
    x
    : fi.highpass(1,sidechainCF)
    : an.amp_follower_ar(0,rel)
    : si.onePoleSwitching(att, 0);


saturator(x) =
    aa.softclipQuadratic2(x)*mix
    + x*(1-mix);




mainGroup(x) = hgroup("[0]",x);
attGroup(x) = mainGroup(vgroup("[1]attack", x));
relGroup(x) = mainGroup(vgroup("[2]release", x));

detectorGroup(x) = mainGroup(vgroup("[0]detector", x));

metersGroup(x) = vgroup("[0]", x);
paramsGroup(x) = hgroup("[1]", x);
