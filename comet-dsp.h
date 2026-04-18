/*******************************************************************************
The block below describes the properties of this module, and is read by
 the Projucer to automatically generate project code that uses it.
 For details about the syntax and how to create or use a module, see the
 JUCE Module Format.md file.


 BEGIN_JUCE_MODULE_DECLARATION

  ID:                 comet-dsp
  vendor:             juce
  version:            8.0.10
  name:               JUCE DSP classes
  description:        Classes for audio buffer manipulation, digital audio processing, filtering, oversampling, fast math functions etc.
  website:            http://www.juce.com/juce
  license:            AGPLv3/Commercial
  minimumCppStandard: 17

  dependencies:       juce_audio_formats
  OSXFrameworks:      Accelerate
  iOSFrameworks:      Accelerate

 END_JUCE_MODULE_DECLARATION

*******************************************************************************/

#pragma once
#define VIATOR_MODULES_H_INCLUDED

#include <juce_dsp/juce_dsp.h>
#include "modules/dsp/distortion/Circle_Map.h"
#include "modules/dsp/distortion/Class_B_Amp.h"
#include "modules/dsp/eq/Filter.h"