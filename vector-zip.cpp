// Copyright 2025 Tenstorrent Corporation.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <iostream>
#include <cfenv>
#include <cmath>
#include <climits>
#include <cassert>
#include "crypto-util.hpp"
#include "functors.hpp"
#include "instforms.hpp"
#include "DecodedInst.hpp"
#include "Hart.hpp"


using namespace WdRiscv;


template<typename URV>
template<typename ELEM_TYPE>
void
Hart<URV>::vzip_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned groupx8,
                   unsigned start, bool masked)
{
  ELEM_TYPE dest{};

  // Zvzip v0.3: vzip.vv writes VL elements into a destination group with EMUL=LMUL from
  // two source groups with EMUL=LMUL/2 (like an extending instruction such as vzext.vf2).
  // Masking, prestart, body, and tail handling are the base ones applied to destination
  // element indices. The caller guarantees that groupx8/2 is a valid (non-zero) EMUL.
  // As in vunzip_v, groups are clamped to one register so that tail elements of a
  // fractional LMUL (up to VLEN/SEW) can be accessed.
  unsigned one = VecRegs::groupMultiplierX8(GroupMultiplier::One);
  unsigned srcGroupx8 = std::max(one, groupx8 / 2);
  unsigned destGroupx8 = std::max(one, groupx8);
  unsigned elems = vecRegs_.elemMax();

  if (start >= vecRegs_.elemCount())
    return;

  for (unsigned ix = start; ix < elems; ++ix)
    {
      if (vecRegs_.isDestActive(vd, ix, destGroupx8, masked, dest))
        {
          // Even destination elements come from the first source, odd ones from the
          // second. With odd VL the first source supplies one more element.
          if ((ix % 2) == 0)
            vecRegs_.read(vs1, ix/2, srcGroupx8, dest);
          else
            vecRegs_.read(vs2, ix/2, srcGroupx8, dest);
        }
      vecRegs_.write(vd, ix, destGroupx8, dest);
    }
}


template <typename URV>
void
Hart<URV>::execVzip_vv(const DecodedInst* di)
{
  if (not checkVecIntInst(di))
    return;

  unsigned groupx8 = vecRegs_.groupMultiplierX8();
  unsigned sewBits = vecRegs_.elemWidthInBits();
  bool valid = isRvzvzip();

  // Sources have EMUL=LMUL/2 and EEW=SEW: reserved if SEW is too large for that, that is,
  // if 2*SEW > LMUL*ELEN (this also excludes LMUL=1/8). LMUL=8 is legal (sources use 4).
  valid = valid and 2*sewBits*8 <= groupx8*vecRegs_.elen();
  if (not valid)
    {
      postVecFail(di);
      return;
    }

  bool masked = di->isMasked();
  unsigned vd = di->op0(),  vs1 = di->op1(),  vs2 = di->op2();
  unsigned start = csRegs_.peekVstart();
  ElementWidth sew = vecRegs_.elemWidth();

  unsigned srcGroupx8 = groupx8 / 2;
  unsigned destGroup = groupx8 <= 8 ? 1 : groupx8 / 8;
  unsigned srcGroup = srcGroupx8 <= 8 ? 1 : srcGroupx8 / 8;

  // For reporting: record the group of each operand.
  vecRegs_.setIthOpEmul(0, destGroup);
  vecRegs_.setIthOpEmul(1, srcGroup);
  vecRegs_.setIthOpEmul(2, srcGroup);

  // Register numbers must be multiples of their group size.
  valid = (vd % destGroup) == 0 and (vs1 % srcGroup) == 0 and (vs2 % srcGroup) == 0;

  // The destination vector register group may overlap a source vector register group if
  // the overlap is in the highest-numbered part of the destination register group and the
  // source EMUL is at least 1, as for widening instructions. If the overlap violates these
  // constraints, the instruction encoding is reserved.
  if (valid)
    {
      bool srcEmulAtLeastOne = srcGroupx8 >= 8;

      auto overlapOk = [vd, destGroup, srcGroup, srcEmulAtLeastOne](unsigned vs)
      {
        bool noOverlap = (vs + srcGroup <= vd) or (vd + destGroup <= vs);
        if (noOverlap)
          return true;

        // Overlap is allowed only in the highest-numbered destination part,
        // and only when source EMUL is at least 1.
        // "Highest-numbered part" means the source group spans the top srcGroup
        // registers of the destination — i.e., vs + srcGroup == vd + destGroup.
        bool overlapAtHighestDestPart = (vd + destGroup <= vs + srcGroup);
        return overlapAtHighestDestPart and srcEmulAtLeastOne;
      };

      valid = overlapOk(vs1) and overlapOk(vs2);
    }
  if (not valid)
    {
      postVecFail(di);
      return;
    }

  using EW = ElementWidth;
  switch (sew)
    {
    case EW::Byte:
      vzip_vv<int8_t>(vd, vs1, vs2, groupx8, start, masked);
      break;
    case EW::Half:
      vzip_vv<int16_t>(vd, vs1, vs2, groupx8, start, masked);
      break;
    case EW::Word:
      vzip_vv<int32_t>(vd, vs1, vs2, groupx8, start, masked);
      break;
    case EW::Word2:
      vzip_vv<int64_t>(vd, vs1, vs2, groupx8, start, masked);
      break;
    default:
      postVecFail(di);
      return;
    }

  postVecSuccess(di);
}


template<typename URV>
template<typename ELEM_TYPE>
void
Hart<URV>::vunzip_v(unsigned vd, unsigned vs1, unsigned groupx8, unsigned start,
                    unsigned elems, bool masked, unsigned offset)
{
  ELEM_TYPE dest{};

  unsigned srcGroupx8 = std::max(VecRegs::groupMultiplierX8(GroupMultiplier::One), groupx8*2);
  unsigned destGroupx8 = std::max(VecRegs::groupMultiplierX8(GroupMultiplier::One), groupx8);

  if (start >= vecRegs_.elemCount())
    return;

  for (unsigned ix = start; ix < elems; ++ix)
    {
      if (vecRegs_.isDestActive(vd, ix, destGroupx8, masked, dest))
	{
          vecRegs_.read(vs1, 2*ix + offset, srcGroupx8, dest);
	}
      vecRegs_.write(vd, ix, destGroupx8, dest);
    }
}


template <typename URV>
void
Hart<URV>::execVunzip_v(const DecodedInst* di, unsigned offset)
{
  if (not checkVecIntInst(di))
    return;

  unsigned groupx8 = vecRegs_.groupMultiplierX8();
  bool valid = isRvzvzip();
  valid = valid and groupx8 < 64;   // Reserved when LMUL is 8.
  if (not valid)
    {
      postVecFail(di);
      return;
    }

  bool masked = di->isMasked();
  unsigned vd = di->op0(),  vs1 = di->op1();
  unsigned start = csRegs_.peekVstart();
  unsigned elems = vecRegs_.elemMax();
  ElementWidth sew = vecRegs_.elemWidth();
  
  if (not checkVecOpsVsEmul(di, groupx8, {vd, vs1}))
    return;

  unsigned srcGroupx8 = 2*groupx8;
  unsigned srcGroup = srcGroupx8 <= 8 ? 1 : srcGroupx8 / 8;
  unsigned destGroup = groupx8 <= 8 ? 1 : groupx8 / 8;
  vecRegs_.setIthOpEmul(1, srcGroup);  // Source EMUL is 2*LMUL.
  valid = (vs1 % srcGroup) == 0;

  // The destination vector register group may overlap the source vector register group if
  // the overlap is in the lowest-numbered part of the source register group. If the
  // overlap violates these constraints, the instruction encoding is reserved.
  if (srcGroup > 1 and valid)
    {
      // Valid overlap requires vd == vs1 (dest is lowest destGroup regs of source).
      // Condition: vd + destGroup <= vs1 + destGroup  →  vd <= vs1.
      // Combined with overlap (vd >= vs1) this enforces vd == vs1.
      bool ok = (vs1 + srcGroup <= vd)  or  (vd + destGroup <= vs1 + destGroup); // No overlap or dest at lowest part of source
      valid = ok;
    }
  if (not valid)
    {
      postVecFail(di);
      return;
    }

  using EW = ElementWidth;
  switch (sew)
    {
    case EW::Byte:
      vunzip_v<int8_t>(vd, vs1, groupx8, start, elems, masked, offset);
      break;
    case EW::Half:
      vunzip_v<int16_t>(vd, vs1, groupx8, start, elems, masked, offset);
      break;
    case EW::Word:
      vunzip_v<int32_t>(vd, vs1, groupx8, start, elems, masked, offset);
      break;
    case EW::Word2:
      vunzip_v<int64_t>(vd, vs1, groupx8, start, elems, masked, offset);
      break;
    default:
      postVecFail(di);
      return;
    }

  postVecSuccess(di);
}


template <typename URV>
void
Hart<URV>::execVunzipe_v(const DecodedInst* di)
{
  unsigned offset = 0;
  execVunzip_v(di, offset);
}


template <typename URV>
void
Hart<URV>::execVunzipo_v(const DecodedInst* di)
{
  unsigned offset = 1;
  execVunzip_v(di, offset);
}


template<typename URV>
template<typename ELEM_TYPE>
void
Hart<URV>::vpaire_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned groupx8,
                     unsigned start, unsigned elems, bool masked)
{
  ELEM_TYPE dest{};
  unsigned destGroupx8 = std::max(VecRegs::groupMultiplierX8(GroupMultiplier::One), groupx8);

  if (start >= vecRegs_.elemCount())
    return;

  for (unsigned ix = start; ix < elems; ++ix)
    {
      if (vecRegs_.isDestActive(vd, ix, destGroupx8, masked, dest))
	{
          if ((ix % 2) == 0)
            vecRegs_.read(vs1, ix, groupx8, dest);
          else
            vecRegs_.read(vs2, ix - 1, groupx8, dest);
	}
      vecRegs_.write(vd, ix, destGroupx8, dest);
    }
}


template <typename URV>
void
Hart<URV>::execVpaire_vv(const DecodedInst* di)
{
  if (not checkVecIntInst(di))
    return;

  bool valid = preVecExec() and isRvzvzip();

  unsigned groupx8 = vecRegs_.groupMultiplierX8();
  unsigned group = groupx8 <= 8 ? 1 : groupx8 / 8;

  bool masked = di->isMasked();

  unsigned vd = di->op0(),  vs1 = di->op1(),  vs2 = di->op2();
  valid = valid and (vd % group) == 0 and (vs1 % group) == 0 and (vs2 % group) == 0;

  // The destination register cannot overlap the source registers and, if masked, cannot
  // overlap the mask register.
  bool ok = (vs1 + group <= vd) or (vd + group <= vs1);  // No dest overlap with vs1
  ok = ok and ((vs2 + group <= vd) or (vd + group <= vs2)); // No dest overlap with vs2
  valid = valid and ok;
  if (masked)
    valid = valid and (vs1 > 0) and (vs2 > 0);
  
  if (not valid)
    {
      postVecFail(di);
      return;
    }

  if (not checkVecOpsVsEmul(di, groupx8, {vd, vs1, vs2}))
    return;

  unsigned start = csRegs_.peekVstart();
  unsigned elems = vecRegs_.elemMax();
  ElementWidth sew = vecRegs_.elemWidth();

  using EW = ElementWidth;
  switch (sew)
    {
    case EW::Byte:
      vpaire_vv<int8_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    case EW::Half:
      vpaire_vv<int16_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    case EW::Word:
      vpaire_vv<int32_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    case EW::Word2:
      vpaire_vv<int64_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    default:
      postVecFail(di);
      return;
    }

  postVecSuccess(di);
}


template<typename URV>
template<typename ELEM_TYPE>
void
Hart<URV>::vpairo_vv(unsigned vd, unsigned vs1, unsigned vs2, unsigned groupx8,
                     unsigned start, unsigned elems, bool masked)
{
  ELEM_TYPE dest{};
  unsigned destGroupx8 = std::max(VecRegs::groupMultiplierX8(GroupMultiplier::One), groupx8);

  if (start >= vecRegs_.elemCount())
    return;

  for (unsigned ix = start; ix < elems; ++ix)
    {
      if (vecRegs_.isDestActive(vd, ix, destGroupx8, masked, dest))
	{
          if ((ix % 2) == 0)
            {
              dest = 0;
              // Zvzip: if vl is odd, the result for element vl-1 is 0 and the source
              // element at index vl is not read. Since vl <= VLMAX this also keeps the
              // read inside the register group when LMUL < 1 (elemMax() is VLEN/SEW there
              // and can exceed VLMAX, e.g. VLEN=64, SEW=8, LMUL=1/8).
              if (ix + 1 < vecRegs_.elemCount())
                vecRegs_.read(vs1, ix + 1, groupx8, dest);
            }
          else
            vecRegs_.read(vs2, ix, groupx8, dest);
	}
      vecRegs_.write(vd, ix, destGroupx8, dest);
    }
}


template <typename URV>
void
Hart<URV>::execVpairo_vv(const DecodedInst* di)
{
  if (not checkVecIntInst(di))
    return;

  bool valid = preVecExec() and isRvzvzip();

  unsigned groupx8 = vecRegs_.groupMultiplierX8();
  unsigned group = groupx8 <= 8 ? 1 : groupx8 / 8;

  bool masked = di->isMasked();

  unsigned vd = di->op0(),  vs1 = di->op1(),  vs2 = di->op2();
  valid = valid and (vd % group) == 0 and (vs1 % group) == 0 and (vs2 % group) == 0;

  // The destination register cannot overlap the source registers and, if masked, cannot
  // overlap the mask register.
  bool ok = (vs1 + group <= vd) or (vd + group <= vs1);  // No dest overlap with vs1
  ok = ok and ((vs2 + group <= vd) or (vd + group <= vs2)); // No dest overlap with vs2
  valid = valid and ok;
  if (masked)
    valid = valid and (vs1 > 0) and (vs2 > 0);
  
  if (not valid)
    {
      postVecFail(di);
      return;
    }

  if (not checkVecOpsVsEmul(di, groupx8, {vd, vs1, vs2}))
    return;

  unsigned start = csRegs_.peekVstart();
  unsigned elems = vecRegs_.elemMax();
  ElementWidth sew = vecRegs_.elemWidth();

  using EW = ElementWidth;
  switch (sew)
    {
    case EW::Byte:
      vpairo_vv<int8_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    case EW::Half:
      vpairo_vv<int16_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    case EW::Word:
      vpairo_vv<int32_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    case EW::Word2:
      vpairo_vv<int64_t>(vd, vs1, vs2, groupx8, start, elems, masked);
      break;
    default:
      postVecFail(di);
      return;
    }

  postVecSuccess(di);
}


template class WdRiscv::Hart<uint32_t>;
template class WdRiscv::Hart<uint64_t>;
