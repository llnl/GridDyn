/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "LoadTemplateManager.h"
#include "ReaderInfo.h"
#include "core/CoreExceptions.h"
#include "core/CoreObject.h"
#include "core/coreDefinitions.hpp"
#include "fileInput.h"
#include "gmlc/utilities/stringConversion.h"
#include "gmlc/utilities/stringOps.h"
#include "gridDynReadDyrModels.h"
#include "griddyn/GridArea.h"
#include "griddyn/GridBus.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/generators/RenewableGenerator.h"
#include "griddyn/loads/LoadTemplateAdapters.h"
#include "griddyn/renewables/REECA1.h"
#include "griddyn/renewables/REPCA1.h"
#include "griddyn/renewables/REPCB.h"
#include "loadModelReaderHelper.h"
#include "readerHelper.h"
#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace griddyn {
namespace {
    struct UnsupportedDydModelSummary {
        std::size_t mCount = 0;
        std::size_t mFirstLine = 0;
        std::string mFirstBus;
        std::string mFirstMachine;
    };

    struct IgnoredDydParameterSummary {
        std::size_t mCount = 0;
        std::size_t mFirstLine = 0;
        std::string mFirstBus;
        std::string mFirstMachine;
        std::string mFirstValue;
    };

    bool isDydParameterValue(std::string_view value, double expected)
    {
        const std::string valueString{value};
        char* parseEnd = nullptr;
        const double parsedValue = std::strtod(valueString.c_str(), &parseEnd);
        return (parseEnd != valueString.c_str()) &&
            (parseEnd == valueString.c_str() + valueString.size()) && std::isfinite(parsedValue) &&
            (parsedValue == expected);
    }

    bool isZeroDydParameter(std::string_view value)
    {
        return isDydParameterValue(value, 0.0);
    }

    std::string formatDydNumber(double value)
    {
        return std::format("{:.17g}", value);
    }

    double wtgtInitialSpeed(const std::vector<double>& params)
    {
        // A zero W0 uses the default seed. When a torque controller is
        // present the renewable host initializes both shaft speeds from it.
        return params.size() > 5U && params[5] != 0.0 ? params[5] : 1.0;
    }

    void addIgnoredDydParameter(IgnoredDydParameterSummary& summary,
                                const stringVec& lineTokens,
                                std::size_t recordLineNumber,
                                std::string_view value)
    {
        ++summary.mCount;
        if (summary.mFirstLine == 0U) {
            summary.mFirstLine = recordLineNumber;
            summary.mFirstBus = lineTokens.empty() ? "<missing>" : lineTokens[0];
            summary.mFirstMachine = (lineTokens.size() > 2U) ? lineTokens[2] : "<missing>";
            summary.mFirstValue = value;
        }
    }

    bool isDydDirectModel(std::string_view modelName)
    {
        static constexpr std::array directModels{
            "gencls", "genrou", "genroe", "gensae",  "gensal",  "esdc1a", "esdc2a", "ieeet1",
            "ieeet3", "ieeex1", "ac7b",   "ac8b",    "esst1a",  "esst2a", "esst3a", "esst4b",
            "expic1", "scrx",   "esac6a", "exst1",   "exac1",   "esac1a", "esac2a", "exac2",
            "exac4",  "exdc2",  "tgov1",  "hygov",   "gast",    "ggov1",  "ieeeg1", "ieesgo",
            "ieeest", "iee2st", "pss2a",  "pss2b",   "stab3",   "sexs",   "ieeeg2", "ieeevc",
            "regca1", "regcp1", "reeca1", "reeca1e", "reeca1g", "reecb1", "repca1", "regcv1",
            "regcv2", "regf1",  "regf2",  "regf3",   "wtdta1",  "wtara1", "wtpta1", "wttqa1",
            "wtds",   "wt3g1",  "wt3e1",  "wt4g1",   "wt4e1",   "epcgen", "gpwscc", "stab2a",
            "comp",   "oel3c",  "oel4c",  "uel1",    "uel2c",   "ieeex2", "ieex2a", "exac3",
            "esac3a", "exst3",  "ieeet4", "ieeex4",  "exdc4",   "st5b",   "esst5b", "ieeet5",
            "ieet5a", "ieeex3", "exst2",  "exst2a",  "st6b",    "esst6b", "st7b",   "esst7b",
            "st7c",   "wsieg1", "wehgov", "esac8b",  "urst5t",  "exdc1",  "gentpf", "cim5bl",
            "cimtr2", "motor1"};
        const auto normalized = gmlc::utilities::convertToLowerCase(modelName);
        return std::ranges::any_of(directModels, [normalized](const char* directModel) {
            return normalized == directModel;
        });
    }

    std::optional<LoadTemplateScope> getDydWSCCLoadScope(std::string_view modelName)
    {
        if (modelName == "wlwscc") {
            return LoadTemplateScope::System;
        }
        if (modelName == "alwscc") {
            return LoadTemplateScope::Area;
        }
        if (modelName == "zlwscc") {
            return LoadTemplateScope::Zone;
        }
        if (modelName == "blwscc") {
            return LoadTemplateScope::Bus;
        }
        return std::nullopt;
    }

    bool isDydIgnoredNonessentialModel(std::string_view modelName)
    {
        static constexpr std::array ignoredModels{"fmetr", "vmetr", "lsdt1"};
        return std::ranges::any_of(ignoredModels, [modelName](const char* ignoredModel) {
            return modelName == ignoredModel;
        });
    }

    WSCCParameters parseWSCCParameters(const stringVec& payload, std::string_view modelName)
    {
        if ((payload.size() != 10U) && (payload.size() != 11U)) {
            throw InvalidParameterValue(std::string{modelName} +
                                        " requires 10 documented parameters and an optional "
                                        "11th VMIN parameter");
        }
        std::array<double, 11> values{};
        for (std::size_t index = 0; index < payload.size(); ++index) {
            char* parseEnd = nullptr;
            values[index] = std::strtod(payload[index].c_str(), &parseEnd);
            if ((parseEnd == payload[index].c_str()) ||
                (parseEnd != payload[index].c_str() + payload[index].size()) ||
                !std::isfinite(values[index])) {
                throw InvalidParameterValue(std::string{modelName} + " parameter " +
                                            std::to_string(index + 1U) + " is not a finite number");
            }
        }
        return WSCCParameters{.p1 = values[0],
                              .q1 = values[1],
                              .p2 = values[2],
                              .q2 = values[3],
                              .p3 = values[4],
                              .q3 = values[5],
                              .p4 = values[6],
                              .q4 = values[7],
                              .lpd = values[8],
                              .lqd = values[9],
                              .vmin = values[10]};
    }

    index_t parseDydSelector(std::string_view value, std::string_view modelName)
    {
        if (value.empty() || value.starts_with('-')) {
            throw InvalidParameterValue(std::string{modelName} +
                                        " selector must be a nonnegative integer");
        }
        std::uint64_t parsedValue = 0;
        const auto result = std::from_chars(value.data(), value.data() + value.size(), parsedValue);
        if ((result.ec != std::errc{}) || (result.ptr != value.data() + value.size()) ||
            (parsedValue > std::numeric_limits<index_t>::max())) {
            throw InvalidParameterValue(std::string{modelName} +
                                        " selector must be a nonnegative integer");
        }
        return static_cast<index_t>(parsedValue);
    }

    bool isDydSectionHeader(std::string_view line)
    {
        const auto normalized = gmlc::utilities::convertToLowerCase(std::string{line});
        return normalized == "lodrep" || normalized == "models" || normalized == "netting" ||
            normalized == "end";
    }

    bool isDydOutOfServiceModelsHeader(std::string_view line)
    {
        const auto normalized = gmlc::utilities::convertToLowerCase(std::string{line});
        return normalized == "list of out of service models";
    }

    bool parseDydHeader(const std::string& line, std::size_t& colon, stringVec& header)
    {
        colon = line.find(':');
        if (colon == std::string::npos) {
            return false;
        }
        header = gmlc::utilities::stringOps::splitlineQuotes(
            line.substr(0, colon),
            " \t\n,",
            gmlc::utilities::stringOps::default_quote_chars,
            gmlc::utilities::stringOps::delimiter_compression::on);
        return header.size() >= 5U;
    }

    std::string canonicalDydModelName(std::string_view modelName)
    {
        auto normalized = gmlc::utilities::convertToLowerCase(modelName);
        if (normalized == "esac7b") {
            return "ac7b";
        }
        if (normalized == "regc_a") {
            return "regca1";
        }
        if (normalized == "reec_b") {
            return "reecb1";
        }
        if (normalized == "reec_a") {
            return "reeca1";
        }
        if (normalized == "repc_a") {
            return "repca1";
        }
        if (normalized == "wtgt_a") {
            return "wtdta1";
        }
        if (normalized == "wtga_a" || normalized == "wtgar_a") {
            return "wtara1";
        }
        if (normalized == "wtgp_a" || normalized == "wtgpt_a") {
            return "wtpta1";
        }
        if (normalized == "wtgq_a" || normalized == "wtgtrq_a") {
            return "wttqa1";
        }
        if (normalized == "wt3e") {
            return "wt3e1";
        }
        if (normalized == "wt3p") {
            return "wtpta1";
        }
        return normalized;
    }

    std::size_t additionalModelDydPayloadSize(std::string_view source)
    {
        if (source == "urst5t") {
            return 10U;
        }
        if (source == "exdc1") {
            return 16U;
        }
        if (source == "gentpf") {
            return 19U;
        }
        if (source == "cim5bl") {
            return 20U;
        }
        if (source == "cimtr2" || source == "motor1") {
            return 12U;
        }
        return 0U;
    }

    enum class AdditionalDydPayloadResult { NOT_HANDLED, INVALID, PREPARED };

    AdditionalDydPayloadResult prepareAdditionalModelDydPayload(std::string_view source,
                                                                const stringVec& sourcePayload,
                                                                stringVec& payload)
    {
        const auto expectedSize = additionalModelDydPayloadSize(source);
        if (expectedSize == 0U) {
            return AdditionalDydPayloadResult::NOT_HANDLED;
        }
        if (sourcePayload.size() != expectedSize) {
            return AdditionalDydPayloadResult::INVALID;
        }
        payload = sourcePayload;
        return AdditionalDydPayloadResult::PREPARED;
    }

    // Convert the positional PSLF fields to the order expected by the
    // existing PSS/E DYR loaders.  PSLF writes a number of model-specific
    // fields after the compatible prefix; those fields are deliberately
    // ignored only where the schema comments in the DYD identify them.
    bool prepareDydPayload(std::string_view sourceModelName,
                           std::string_view modelName,
                           const stringVec& sourcePayload,
                           stringVec& payload)
    {
        const auto source = gmlc::utilities::convertToLowerCase(sourceModelName);

        const auto additionalResult =
            prepareAdditionalModelDydPayload(source, sourcePayload, payload);
        if (additionalResult != AdditionalDydPayloadResult::NOT_HANDLED) {
            return additionalResult == AdditionalDydPayloadResult::PREPARED;
        }

        if (source == "st6b" || source == "esst6b" || source == "st7b" || source == "esst7b" ||
            source == "st7c") {
            if (sourcePayload.size() != (source == "st7b" ? 16U : 17U)) {
                return false;
            }
            payload = sourcePayload;
            return true;
        }
        if (source == "ieeet5" || source == "ieet5a" || source == "ieeex3" || source == "exst2" ||
            source == "exst2a") {
            // Explicit GridDyn compact layout, rather than unspecified PSLF defaults/trailers.
            std::size_t expected = 13U;
            if (source == "ieeet5") {
                expected = 10U;
            } else if (source == "ieeex3") {
                expected = 12U;
            }
            const bool leadLagExtension =
                (source == "exst2" || source == "exst2a") && sourcePayload.size() == 15U;
            if (sourcePayload.size() != expected && !leadLagExtension) {
                return false;
            }
            payload = sourcePayload;
            return true;
        }
        if (source == "st5b" || source == "esst5b") {
            if (sourcePayload.size() != 18U) {
                return false;
            }
            payload = sourcePayload;
            return true;
        }
        if (source == "ieeet4" || source == "ieeex4" || source == "exdc4") {
            if (sourcePayload.size() != 11U && sourcePayload.size() != 12U) {
                return false;
            }
            payload = sourcePayload;
            return true;
        }

        if (source == "esac2a" || source == "pss2b" || source == "esst2a") {
            // Accept only the documented core payloads, including GridDyn's
            // compact ESST2A schema. General PSLF selectors, trailers, and
            // default parameter records are not mapped by this path.
            std::size_t expected = 29U;  // PSS2B
            if (source == "esac2a") {
                expected = 22U;
            } else if (source == "esst2a") {
                expected = 13U;
            }
            if (sourcePayload.size() != expected) {
                return false;
            }
            payload = sourcePayload;
            return true;
        }

        if (source == "ieeet1") {
            // PSLF IEEET1 appends Spdmlt to the PSS/E-compatible parameter
            // list. The native IEEET1 model has no speed-multiplier input.
            if ((sourcePayload.size() != 14U) && (sourcePayload.size() != 15U)) {
                return false;
            }
            payload.assign(sourcePayload.begin(), sourcePayload.begin() + 14);
            return true;
        }

        if ((source == "esdc1a") || (source == "esdc2a")) {
            // PSLF appends UEL and exclim selectors to the PSS/E-compatible
            // fields. The shared exciter models do not expose those inputs.
            if ((sourcePayload.size() != 16U) && (sourcePayload.size() != 18U)) {
                return false;
            }
            payload.assign(sourcePayload.begin(), sourcePayload.begin() + 16);
            return true;
        }

        if (source == "esac6a") {
            // PSLF places Kh, Tj, Th, Vfelim, and Vhmax in a different order
            // from the shared PSS/E loader; Spdmlt follows the core fields.
            if ((sourcePayload.size() != 23U) && (sourcePayload.size() != 24U)) {
                return false;
            }
            static constexpr std::array<std::size_t, 23> esac6aOrder{0U,  1U,  2U,  3U,  4U,  5U,
                                                                     6U,  7U,  8U,  9U,  10U, 14U,
                                                                     11U, 15U, 13U, 12U, 16U, 17U,
                                                                     18U, 19U, 20U, 21U, 22U};
            payload.reserve(sourcePayload.size());
            for (const auto index : esac6aOrder) {
                payload.push_back(sourcePayload[index]);
            }
            if (sourcePayload.size() == 24U) {
                payload.push_back(sourcePayload[23U]);
            }
            return true;
        }

        if (source == "esac7b") {
            // PSLF ESAC7B:
            // Tr Kpr Kir Kdr Tdr Vrmax Vrmin Kpa Kia Vamax Vamin Kp Kl Te
            // Vfemax Vemin Ke Kc Kd Kf1 Kf2 Kf3 Tf E1 SE1 E2 SE2 spdmlt
            // GridDyn's AC7B loader uses the IEEE/PSS/E order and has no
            // spdmlt input.
            static constexpr std::array<std::size_t, 27> ac7bOrder{0U,  1U,  2U,  3U,  4U,  5U,
                                                                   6U,  7U,  8U,  9U,  10U, 11U,
                                                                   12U, 13U, 17U, 18U, 16U, 19U,
                                                                   20U, 21U, 22U, 15U, 14U, 23U,
                                                                   24U, 25U, 26U};
            if (sourcePayload.size() != 28U) {
                return false;
            }
            payload.reserve(ac7bOrder.size());
            for (const auto index : ac7bOrder) {
                payload.push_back(sourcePayload[index]);
            }
            return true;
        }

        if (source == "esst4b") {
            // PSLF ESST4B has Angp between Kp and Ki and carries Vgmax at
            // the end.  GridDyn's Thetap corresponds to Angp; Vgmax is not
            // part of its ESST4B implementation.
            static constexpr std::array<std::size_t, 17> esst4bOrder{
                0U, 1U, 2U, 4U, 5U, 3U, 6U, 7U, 8U, 9U, 10U, 11U, 13U, 16U, 14U, 15U, 12U};
            if (sourcePayload.size() != 18U) {
                return false;
            }
            payload.reserve(esst4bOrder.size());
            for (const auto index : esst4bOrder) {
                payload.push_back(sourcePayload[index]);
            }
            return true;
        }

        if (source == "reec_b") {
            // PSLF REEC_B starts with MVAB, whereas the DYR REECB1 record
            // starts with BUSR.  MVAB is already represented by the static
            // generator/EPC data, and GridDyn currently supports only local
            // control, so synthesize BUSR=0 and move the four flags to the
            // DYR positions.
            if (sourcePayload.size() != 30U) {
                return false;
            }
            payload.emplace_back("0");
            for (std::size_t index = 26U; index < 30U; ++index) {
                payload.push_back(sourcePayload[index]);
            }
            for (std::size_t index = 1U; index < 26U; ++index) {
                payload.push_back(sourcePayload[index]);
            }
            return true;
        }

        if (source == "regc_a") {
            // PSLF REGC_A:
            // LVPLSW RRPWR BRKPT ZEROX LVPL1 VTMAX LVPNT1 LVPNT0 QMIN ACCEL
            // TG TFLTR IQRMAX IQRMIN XE
            // GridDyn's REGCA1 adds TG earlier in the record and uses IOLIM,
            // KHV, and ACCEL in the final positions.  QMIN is the closest
            // static current limit field, while PSLF XE has no REGCA1
            // equivalent; use the model default for KHV instead of shifting
            // either field into the wrong dynamic parameter.
            if (sourcePayload.size() != 15U) {
                return false;
            }
            static constexpr std::array<std::size_t, 11> regcaOrder{
                0U, 10U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 11U};
            payload.reserve(15U);
            for (const auto index : regcaOrder) {
                payload.push_back(sourcePayload[index]);
            }
            payload.emplace_back("0");
            payload.push_back(sourcePayload[12U]);
            payload.push_back(sourcePayload[13U]);
            payload.push_back(sourcePayload[9U]);
            return true;
        }

        if (source == "ggov1") {
            // PSLF GGOV1 stores the governor parameters as R, RSEL, TP, MXE,
            // MNE, ... Tc, Flag, Teng, Tfld, ... Kimw, Pmwset, Aset, Ka,
            // Ta, Db, Tsa, Tsb, Rup, Rdown.  The shared PSS/E loader expects
            // RSELECT and Flag at the front, followed by the remaining
            // compatible parameters.  Pmwset has no corresponding GridDyn
            // state and Trate is retained only for DYR compatibility.
            if (sourcePayload.size() != 35U) {
                return false;
            }
            static constexpr std::array<std::size_t, 29> leadingOrder{1U,  16U, 0U,  2U,  3U,  4U,
                                                                      5U,  6U,  7U,  8U,  9U,  10U,
                                                                      11U, 12U, 13U, 14U, 15U, 17U,
                                                                      18U, 19U, 20U, 21U, 22U, 23U,
                                                                      24U, 25U, 27U, 28U, 29U};
            payload.reserve(35U);
            for (const auto index : leadingOrder) {
                payload.push_back(sourcePayload[index]);
            }
            payload.emplace_back("0.0");  // PSLF has no Trate field.
            for (std::size_t index = 30U; index < sourcePayload.size(); ++index) {
                payload.push_back(sourcePayload[index]);
            }
            return true;
        }

        if (source == "reec_a") {
            // PSLF REEC_A writes MVAB first, then the control parameters,
            // followed by the five control flags and the P/Q voltage curves.
            // REECA1's shared DYR loader expects BUSR, all five flags, then
            // the control parameters and curves.  A zero MVAB means the
            // generator's static machine base, which is GridDyn's convention.
            if (sourcePayload.size() != 51U || !isZeroDydParameter(sourcePayload.front())) {
                return false;
            }
            payload.reserve(51U);
            payload.emplace_back("0");  // local BUSR
            payload.insert(payload.end(), sourcePayload.begin() + 30U, sourcePayload.begin() + 35U);
            payload.insert(payload.end(), sourcePayload.begin() + 1U, sourcePayload.begin() + 30U);
            payload.insert(payload.end(), sourcePayload.begin() + 35U, sourcePayload.end());
            return true;
        }

        if (source == "repc_a") {
            // The optional tail is outflag followed by puflag. The receiving
            // REEC controls interpret the reactive reference via their own flags.
            if (sourcePayload.size() < 30U || sourcePayload.size() > 32U ||
                !isZeroDydParameter(sourcePayload.front()) ||
                (sourcePayload.size() >= 31U && !isZeroDydParameter(sourcePayload[30U]) &&
                 !isDydParameterValue(sourcePayload[30U], 1.0)) ||
                (sourcePayload.size() == 32U && !isDydParameterValue(sourcePayload[31U], 1.0))) {
                return false;
            }
            const auto& deadbandField = sourcePayload[14U];
            char* end = nullptr;
            const double deadband = std::abs(std::strtod(deadbandField.c_str(), &end));
            if (end == deadbandField.c_str() || *end != '\0' || !std::isfinite(deadband)) {
                return false;
            }
            payload.reserve(34U);
            // REPCA1 has four leading fields for remote-bus/measurement
            // options.  The local PSLF form uses zero for all four.
            payload.insert(payload.end(), 4U, "0");
            payload.push_back(sourcePayload[11U]);  // VcompFlag
            payload.push_back(sourcePayload[6U]);  // RefFlag
            payload.push_back(sourcePayload[29U]);  // FreqFlag
            payload.insert(payload.end(),
                           sourcePayload.begin() + 1U,
                           sourcePayload.begin() + 6U);  // Tfltr through Tfv
            payload.insert(payload.end(),
                           sourcePayload.begin() + 7U,
                           sourcePayload.begin() + 11U);  // Vfrz, Rc, Xc, Kc
            payload.push_back(sourcePayload[12U]);  // Emax
            payload.push_back(sourcePayload[13U]);  // Emin
            payload.push_back(formatDydNumber(-deadband));
            payload.push_back(formatDydNumber(deadband));
            payload.insert(payload.end(),
                           sourcePayload.begin() + 15U,
                           sourcePayload.begin() + 29U);  // remaining controller values
            return true;
        }

        if (source == "wtgt_a") {
            // WTGT_A's Ht/Hg/Kshaft form is equivalent to the existing
            // two-mass WTDTA1 form after deriving total inertia, turbine
            // inertia fraction, and the shaft-frequency parameter used by
            // WTDTA1. The leading MVAB field may be zero (machine base) or
            // explicit; preserve an explicit base so the shared loader can
            // convert the inertia and damping to the static generator base.
            if ((sourcePayload.size() != 5U && sourcePayload.size() != 6U)) {
                return false;
            }
            const auto params = gmlc::utilities::str2vector(sourcePayload, kNullVal);
            if (std::any_of(params.begin(), params.end(), [](double value) {
                    return !std::isfinite(value) || value == kNullVal;
                })) {
                return false;
            }
            const double sourceBase = params[0];
            const double turbineInertia = params[1];
            const double generatorInertia = params[2];
            const double totalInertia = turbineInertia + generatorInertia;
            const double initialSpeed = wtgtInitialSpeed(params);
            if (!std::isfinite(sourceBase) || !std::isfinite(turbineInertia) ||
                !std::isfinite(generatorInertia) || !std::isfinite(params[3]) ||
                !std::isfinite(params[4]) || !std::isfinite(initialSpeed) ||
                turbineInertia <= 0.0 || generatorInertia < 0.0 || !std::isfinite(totalInertia) ||
                totalInertia <= 0.0 || params[3] < 0.0 || initialSpeed <= 0.0) {
                return false;
            }
            if (generatorInertia == 0.0 || params[4] <= 0.0) {
                // PowerWorld collapses a zero or negative shaft resonance to
                // its single-mass form. loadDyd selects WTDS for these inputs.
                payload = sourcePayload;
                return true;
            }
            const double htFraction = turbineInertia / totalInertia;
            const double freq1 =
                std::sqrt(params[4] * totalInertia / (2.0 * turbineInertia * generatorInertia));
            if (!std::isfinite(htFraction) || !std::isfinite(freq1) || htFraction <= 0.0 ||
                htFraction >= 1.0 || freq1 <= 0.0) {
                return false;
            }
            payload = {formatDydNumber(totalInertia),
                       "0",
                       formatDydNumber(htFraction),
                       formatDydNumber(freq1),
                       formatDydNumber(params[3]),
                       formatDydNumber(initialSpeed)};
            if (sourceBase > 0.0) {
                payload.push_back(formatDydNumber(sourceBase));
            }
            return true;
        }

        if (source == "wtga_a" || source == "wtgar_a") {
            // The leading PSLF MVAB field is zero for machine-base data.
            if (sourcePayload.size() != 3U || !isZeroDydParameter(sourcePayload.front())) {
                return false;
            }
            payload.assign(sourcePayload.begin() + 1U, sourcePayload.end());
            return true;
        }

        if (source == "wtgp_a" || source == "wtgpt_a") {
            // WTGPT_A and WTPTA1 share the same ten control parameters.
            if (sourcePayload.size() != 11U || !isZeroDydParameter(sourcePayload.front())) {
                return false;
            }
            payload.assign(sourcePayload.begin() + 1U, sourcePayload.end());
            return true;
        }

        if (source == "wtgq_a" || source == "wtgtrq_a") {
            // PSLF DYD order is MVAB, Kip, Kpp, Tp, Twref, Temax, Temin,
            // four power/speed pairs, and Tflag. WTTQA1 puts Tflag first and
            // Kpp before Kip. The optional leading MVAB is only equivalent to
            // the machine base when zero, as used by the supplied DYD cases.
            const bool hasModelBase = sourcePayload.size() == 16U;
            if ((!hasModelBase && sourcePayload.size() != 15U) ||
                (hasModelBase && !isZeroDydParameter(sourcePayload.front()))) {
                return false;
            }
            const auto gains = sourcePayload.begin() + (hasModelBase ? 1 : 0);
            payload.reserve(15U);
            payload.push_back(sourcePayload.back());  // Tflag
            payload.push_back(*(gains + 1));  // Kpp
            payload.push_back(*gains);  // Kip
            payload.insert(payload.end(), gains + 2, sourcePayload.end() - 1);
            return true;
        }

        if (source == "wt3e") {
            // PSLF WT3E and PSS/E WT3E1 use the same core controls but order
            // their fields differently. The final PSLF MWCap is not a WT3E1
            // parameter; the static generator supplies the machine base.
            // WT3E1 also has four reserved PSS/E fields before the controls.
            if (sourcePayload.size() != 33U) {
                return false;
            }
            const auto sourceValues = gmlc::utilities::str2vector(sourcePayload, kNullVal);
            if (std::any_of(sourceValues.begin(), sourceValues.end(), [](double value) {
                    return !std::isfinite(value) || value == kNullVal;
                })) {
                return false;
            }
            payload.reserve(37U);
            payload.push_back(sourcePayload[0U]);  // VARFLG
            payload.push_back(sourcePayload[1U]);  // VLTFLG
            payload.insert(payload.end(), 4U, "0");
            static constexpr std::array<std::size_t, 30> wt3eOrder{31U, 29U, 28U, 25U, 2U,  3U,
                                                                   4U,  6U,  7U,  18U, 19U, 9U,
                                                                   26U, 8U,  5U,  16U, 21U, 20U,
                                                                   17U, 23U, 22U, 30U, 24U, 27U,
                                                                   10U, 11U, 12U, 13U, 14U, 15U};
            for (std::size_t index = 0; index < wt3eOrder.size(); ++index) {
                payload.push_back(sourcePayload[wt3eOrder[index]]);
                if (index == 13U) {
                    payload.push_back(formatDydNumber(-sourceValues[8U]));  // RPMIN
                }
            }
            return true;
        }

        if (source == "wt3p") {
            // WT3P is the first-generation equivalent of WTPTA1 without its
            // Kcc cross term. Its fixed Pset is carried as an additional
            // WTPTA1 parameter so it is not silently discarded.
            if (sourcePayload.size() != 9U) {
                return false;
            }
            const auto sourceValues = gmlc::utilities::str2vector(sourcePayload, kNullVal);
            if (std::any_of(sourceValues.begin(), sourceValues.end(), [](double value) {
                    return !std::isfinite(value) || value == kNullVal;
                })) {
                return false;
            }
            payload = {sourcePayload[1U],
                       sourcePayload[0U],
                       sourcePayload[3U],
                       sourcePayload[2U],
                       "0",
                       sourcePayload[7U],
                       sourcePayload[4U],
                       sourcePayload[5U],
                       sourcePayload[6U],
                       formatDydNumber(-sourceValues[6U]),
                       sourcePayload[8U]};
            return true;
        }

        if (source == "wt3t") {
            // WT3T combines aerodynamics and the shaft. loadDyd splits it into
            // the existing WTARA1 and WTDS/WTDTA1 components to retain the
            // renewable-component role boundaries.
            if (sourcePayload.size() != 8U) {
                return false;
            }
            payload = sourcePayload;
            return true;
        }

        if (source == "genrou" && sourcePayload.size() >= 15U) {
            // PSLF orders these fields as H, D, Ra, Xd, Xq, Xdp, Xqp,
            // Xdpp, Xl, Tdop, Tqop, Tdopp, Tqopp, S1, S12. Older DYD test
            // files used the PSS/E order; retain those when the PSLF reactance
            // and time-constant positions are not plausible.
            const auto values = gmlc::utilities::str2vector(sourcePayload, kNullVal);
            const bool pslfOrder = values[0] > 0.0 && values[3] > values[5] &&
                values[5] >= values[7] && values[4] >= values[6] && values[6] >= values[7] &&
                values[9] > 0.0 && values[11] > 0.0 && values[12] > 0.0;
            if (pslfOrder) {
                static constexpr std::array<std::size_t, 14> genrouOrder{
                    9U, 11U, 10U, 12U, 0U, 1U, 3U, 4U, 5U, 6U, 7U, 8U, 13U, 14U};
                payload.reserve(genrouOrder.size());
                for (const auto index : genrouOrder) {
                    payload.push_back(sourcePayload[index]);
                }
                return true;
            }
        }

        if (source == "esac1a") {
            // PSLF ESAC1A order is TR, TB, TC, KA, TA, VAMAX, VAMIN, TE,
            // KF, TF, KC, KD, KE, E1, SE1, E2, SE2, VRMAX, VRMIN, Spdmlt.
            // The shared PSS/E DYR loader expects VRMAX/VRMIN before TE and
            // VAMAX/VAMIN at the end. Spdmlt is not part of the PSS/E record.
            static constexpr std::array<std::size_t, 19> esac1aOrder{0U,
                                                                     1U,
                                                                     2U,
                                                                     3U,
                                                                     4U,
                                                                     17U,
                                                                     18U,
                                                                     7U,
                                                                     8U,
                                                                     9U,
                                                                     10U,
                                                                     11U,
                                                                     12U,
                                                                     13U,
                                                                     14U,
                                                                     15U,
                                                                     16U,
                                                                     5U,
                                                                     6U};
            if (sourcePayload.size() < esac1aOrder.size()) {
                return false;
            }
            payload.reserve(esac1aOrder.size());
            for (const auto index : esac1aOrder) {
                payload.push_back(sourcePayload[index]);
            }
            return true;
        }

        std::size_t payloadLimit = 0U;
        // GENSAL and HYGOV consume 12-field prefixes. Extended HYGOV records
        // append options (trip, deadband, curves, and blade control) that
        // GridDyn does not currently implement.
        if ((modelName == "gensal") || (modelName == "hygov")) {
            payloadLimit = 12U;
        } else if (modelName == "genrou") {
            payloadLimit = 14U;
        } else if (modelName == "exac1") {
            payloadLimit = 17U;
        } else if (modelName == "gast") {
            payloadLimit = 9U;
        } else if (modelName == "ggov1") {
            payloadLimit = 35U;
        } else if (modelName == "ieeeg1") {
            payloadLimit = 20U;
        } else if (modelName == "ieeest") {
            // PSLF IEEEST appends Tdelay after the 19 PSS/E parameters;
            // StabilizerIEEEST does not currently implement that delay. The
            // DYD reader warns when this trailing parameter is nonzero.
            payloadLimit = 19U;
        } else if (modelName == "gpwscc") {
            payloadLimit = 32U;
        } else if (modelName == "regca1") {
            payloadLimit = 15U;
        }
        if ((payloadLimit != 0U) && (sourcePayload.size() < payloadLimit)) {
            return false;
        }
        const auto end = (payloadLimit == 0U) ? sourcePayload.size() : payloadLimit;
        payload.assign(sourcePayload.begin(), sourcePayload.begin() + end);
        return true;
    }

    bool prepareEpcgenPayload(const stringVec& rawPayload, stringVec& payload)
    {
        static constexpr std::array<std::string_view, 12> fieldNames{"rsrc",
                                                                     "xsrc",
                                                                     "tfrq",
                                                                     "ofpdb",
                                                                     "ufpdb",
                                                                     "ofpdroop",
                                                                     "ufpdroop",
                                                                     "vbreak",
                                                                     "imax",
                                                                     "pmax",
                                                                     "pmin",
                                                                     "pref"};
        static constexpr std::array<std::string_view, 12> defaults{"0.0",
                                                                   "0.0",
                                                                   "0.1",
                                                                   "60.1",
                                                                   "59.9",
                                                                   "1.67",
                                                                   "1.67",
                                                                   "0.7",
                                                                   "1.0",
                                                                   "1.0",
                                                                   "-1.0",
                                                                   "0.0"};
        std::array<std::string, fieldNames.size()> values;
        for (std::size_t index = 0; index < fieldNames.size(); ++index) {
            values[index] = defaults[index];
        }

        bool sawNamedField = false;
        for (std::size_t index = 0; index < rawPayload.size(); ++index) {
            const auto token = gmlc::utilities::stringOps::removeQuotes(rawPayload[index]);
            const auto normalized = gmlc::utilities::convertToLowerCase(token);
            std::size_t fieldIndex = 0U;
            while ((fieldIndex < fieldNames.size()) && (fieldNames[fieldIndex] != normalized)) {
                ++fieldIndex;
            }
            if (fieldIndex < fieldNames.size()) {
                if (index + 1U >= rawPayload.size()) {
                    return false;
                }
                const auto value = gmlc::utilities::stringOps::removeQuotes(rawPayload[++index]);
                if (value.empty() || value.contains('=')) {
                    return false;
                }
                values[fieldIndex] = value;
                sawNamedField = true;
                continue;
            }

            // #4, the model library name, and the library version identify
            // the PSLF model schema; they are not EPCGEN dynamic values.
            if (token.empty() || token.starts_with('#') || token == "epsbes.p" ||
                token == "convepc.p") {
                continue;
            }
            if (!sawNamedField && token.find_first_not_of("0123456789") == std::string::npos) {
                continue;
            }
            // A v7 EPCGEN record is named. Reject an unexpected token rather
            // than treating it as a positional value with the wrong meaning.
            return false;
        }
        if (!sawNamedField) {
            return false;
        }
        payload.assign(values.begin(), values.end());
        return true;
    }

    void addUnsupportedModel(std::map<std::string, UnsupportedDydModelSummary>& unsupportedModels,
                             std::string_view modelName,
                             const stringVec& lineTokens,
                             std::size_t recordLineNumber)
    {
        auto& summary = unsupportedModels[std::string{modelName}];
        ++summary.mCount;
        if (summary.mFirstLine == 0U) {
            summary.mFirstLine = recordLineNumber;
            summary.mFirstBus = lineTokens.empty() ? "<missing>" : lineTokens[0];
            summary.mFirstMachine = (lineTokens.size() > 2U) ? lineTokens[2] : "<missing>";
        }
    }

    struct DydInputRecord {
        std::size_t mLineNumber;
        stringVec mHeader;
        std::string mPayloadText;
    };

    struct DydPayload {
        stringVec mPositional;
        stringVec mNormalized;
        bool mHasUnsupportedField = false;
        bool mIsSupported = false;
    };

    struct DydLoadContext {
        DydLoadContext(CoreObject* parentObject,
                       const std::string& fileName,
                       bool disableStabilizers):
            mParentObject(parentObject), mFileName(fileName),
            mDisableStabilizers(disableStabilizers)
        {
        }

        CoreObject* mParentObject;
        const std::string& mFileName;
        bool mDisableStabilizers;
        count_t mZeroGainStabilizers = 0;
        std::map<std::string, UnsupportedDydModelSummary> mUnsupportedModels;
        std::map<std::string, UnsupportedDydModelSummary> mIgnoredNonessentialModels;
        std::vector<DydInputRecord> mSharedPlantRecords;
        std::vector<std::pair<std::size_t, stringVec>> mPlantVoltageOutputs;
        UnsupportedDydModelSummary mSingleMassWtgtFallbacks;
        IgnoredDydParameterSummary mIgnoredIeeestTdelay;
        IgnoredDydParameterSummary mIgnoredIeeet1Spdmlt;
        IgnoredDydParameterSummary mIgnoredDcExciterSelectors;
        IgnoredDydParameterSummary mIgnoredEsac1aSpdmlt;
        LoadTemplateManager mWsccLoadTemplates;
        bool mHasWsccLoadTemplates = false;
    };

    std::vector<std::pair<std::size_t, std::string>> readDydInputLines(std::ifstream& file)
    {
        std::vector<std::pair<std::size_t, std::string>> inputLines;
        std::string line;
        std::size_t lineNumber = 0U;
        while (std::getline(file, line)) {
            ++lineNumber;
            gmlc::utilities::stringOps::trimString(line);
            if (!line.empty() && !line.starts_with('#')) {
                inputLines.emplace_back(lineNumber, line);
            }
        }
        return inputLines;
    }

    std::optional<DydInputRecord>
        nextDydInputRecord(const std::vector<std::pair<std::size_t, std::string>>& inputLines,
                           std::size_t& lineIndex,
                           bool& inOutOfServiceModels)
    {
        while (lineIndex < inputLines.size()) {
            const auto& [recordLineNumber, firstLine] = inputLines[lineIndex];
            if (isDydOutOfServiceModelsHeader(firstLine)) {
                inOutOfServiceModels = true;
                ++lineIndex;
                continue;
            }
            if (isDydSectionHeader(firstLine)) {
                inOutOfServiceModels = false;
                ++lineIndex;
                continue;
            }
            if (inOutOfServiceModels) {
                ++lineIndex;
                continue;
            }

            std::size_t colon = 0U;
            stringVec header;
            if (!parseDydHeader(firstLine, colon, header)) {
                ++lineIndex;
                continue;
            }

            std::string payloadText = firstLine.substr(colon + 1U);
            ++lineIndex;
            while (lineIndex < inputLines.size()) {
                std::size_t nextColon = 0U;
                stringVec nextHeader;
                const auto& nextLine = inputLines[lineIndex].second;
                if (parseDydHeader(nextLine, nextColon, nextHeader) ||
                    isDydSectionHeader(nextLine) || isDydOutOfServiceModelsHeader(nextLine)) {
                    break;
                }
                payloadText.push_back(' ');
                payloadText.append(nextLine);
                ++lineIndex;
            }
            return DydInputRecord{.mLineNumber = recordLineNumber,
                                  .mHeader = std::move(header),
                                  .mPayloadText = std::move(payloadText)};
        }
        return std::nullopt;
    }

    DydPayload prepareDydRecordPayload(DydLoadContext& context,
                                       std::string_view sourceModelName,
                                       std::string_view canonicalModelName,
                                       const stringVec& header,
                                       const stringVec& lineTokens,
                                       std::size_t recordLineNumber,
                                       const stringVec& rawPayload)
    {
        DydPayload payload;
        if (sourceModelName == "epcgen") {
            payload.mIsSupported = prepareEpcgenPayload(rawPayload, payload.mNormalized);
            return payload;
        }

        std::string gpwsccMWCap;
        for (const auto& token : rawPayload) {
            if (token.empty() || token == "/" || token.starts_with('#')) {
                continue;
            }
            if ((canonicalModelName == "comp" || canonicalModelName == "oel3c" ||
                 canonicalModelName == "oel4c" || canonicalModelName == "uel1" ||
                 canonicalModelName == "uel2c" || canonicalModelName == "ieeex2" ||
                 canonicalModelName == "ieex2a" || canonicalModelName == "exac3" ||
                 canonicalModelName == "esac3a" || canonicalModelName == "exst3" ||
                 canonicalModelName == "ieeet4" || canonicalModelName == "ieeex4" ||
                 canonicalModelName == "exdc4" || canonicalModelName == "st5b" ||
                 canonicalModelName == "esst5b" || canonicalModelName == "ieeet5" ||
                 canonicalModelName == "ieet5a" || canonicalModelName == "ieeex3" ||
                 canonicalModelName == "exst2" || canonicalModelName == "exst2a" ||
                 canonicalModelName == "st6b" || canonicalModelName == "esst6b" ||
                 canonicalModelName == "st7b" || canonicalModelName == "esst7b" ||
                 canonicalModelName == "st7c") &&
                token.contains('=')) {
                // These documented compact payloads are strictly positional.
                payload.mHasUnsupportedField = true;
                break;
            }
            const auto lowerToken = gmlc::utilities::convertToLowerCase(token);
            if (lowerToken.starts_with("mwcap=")) {
                if (canonicalModelName == "gpwscc") {
                    if (!gpwsccMWCap.empty()) {
                        payload.mHasUnsupportedField = true;
                        break;
                    }
                    gpwsccMWCap = token.substr(6U);
                    if (gpwsccMWCap.empty()) {
                        payload.mHasUnsupportedField = true;
                        break;
                    }
                }
                continue;
            }
            if (lowerToken.starts_with("mva=")) {
                if (sourceModelName == "repc_a" && !isZeroDydParameter(token.substr(4U))) {
                    payload.mHasUnsupportedField = true;
                    break;
                }
                continue;
            }
            if (token.contains('=')) {
                payload.mHasUnsupportedField = true;
                break;
            }
            payload.mPositional.push_back(token);
        }

        if ((sourceModelName == "ieeest") && (payload.mPositional.size() > 19U) &&
            !isZeroDydParameter(payload.mPositional[19U])) {
            addIgnoredDydParameter(context.mIgnoredIeeestTdelay,
                                   lineTokens,
                                   recordLineNumber,
                                   payload.mPositional[19U]);
        }
        if ((sourceModelName == "ieeet1") && (payload.mPositional.size() > 14U) &&
            !isZeroDydParameter(payload.mPositional[14U])) {
            addIgnoredDydParameter(context.mIgnoredIeeet1Spdmlt,
                                   lineTokens,
                                   recordLineNumber,
                                   payload.mPositional[14U]);
        }
        if (((sourceModelName == "esdc1a") || (sourceModelName == "esdc2a")) &&
            (payload.mPositional.size() == 18U) &&
            (!isZeroDydParameter(payload.mPositional[16U]) || (payload.mPositional[17U] != "1"))) {
            const auto selectors =
                "UEL=" + payload.mPositional[16U] + ", exclim=" + payload.mPositional[17U];
            addIgnoredDydParameter(context.mIgnoredDcExciterSelectors,
                                   lineTokens,
                                   recordLineNumber,
                                   selectors);
        }
        if ((sourceModelName == "esac1a") && (payload.mPositional.size() > 19U) &&
            !isZeroDydParameter(payload.mPositional[19U])) {
            addIgnoredDydParameter(context.mIgnoredEsac1aSpdmlt,
                                   lineTokens,
                                   recordLineNumber,
                                   payload.mPositional[19U]);
        }
        if ((canonicalModelName == "gpwscc") && !payload.mHasUnsupportedField) {
            if (gpwsccMWCap.empty()) {
                payload.mHasUnsupportedField = true;
            } else {
                payload.mPositional.insert(payload.mPositional.begin(), gpwsccMWCap);
            }
        }
        if (!payload.mHasUnsupportedField && payload.mPositional.size() == 1U &&
            gmlc::utilities::convertToLowerCase(
                gmlc::utilities::stringOps::removeQuotes(payload.mPositional.front())) == "def") {
            stringVec referenceParameters;
            if (detail::makeControllerReferencePayload(canonicalModelName, referenceParameters)) {
                payload.mPositional = std::move(referenceParameters);
                std::string_view profile = "OpenIPSL WEHGOV full-curve";
                if (canonicalModelName == "esac8b") {
                    profile = "OPAL-RT ESAC8B";
                } else if (canonicalModelName == "wsieg1") {
                    profile = "OpenIPSL WSIEG1 HP (LP fractions zero)";
                }
                logging::warning(
                    context.mParentObject,
                    "{}:{} {} def record uses the documented {} reference profile; PSLF-version defaults and trajectories are unverified",
                    context.mFileName,
                    recordLineNumber,
                    sourceModelName,
                    profile);
            }
        }
        if ((sourceModelName == "esst5b" || sourceModelName == "st5b") &&
            payload.mPositional.size() == 1U &&
            gmlc::utilities::convertToLowerCase(payload.mPositional.front()) == "def") {
            // Explicit compatibility choice: this fixture does not publish its PSLF defaults.
            payload.mPositional = {"0.025",
                                   "0.1",
                                   "0.2",
                                   "1",
                                   "1",
                                   "1",
                                   "10",
                                   "-10",
                                   "0.58",
                                   "0.3",
                                   "1",
                                   "1",
                                   "1",
                                   "1",
                                   "1",
                                   "1",
                                   "1",
                                   "1"};
            logging::warning(
                context.mParentObject,
                "{}:{} {} default record uses OpenIPSL ST5B defaults; PSLF-version trajectory parity is unverified",
                context.mFileName,
                recordLineNumber,
                sourceModelName);
        }
        if ((sourceModelName == "esst6b" || sourceModelName == "esst7b") &&
            payload.mPositional.size() == 1U &&
            gmlc::utilities::convertToLowerCase(payload.mPositional.front()) == "def") {
            // The corpus does not publish PSLF 16.1 defaults. Use an explicit sample profile.
            if (sourceModelName == "esst6b") {
                payload.mPositional = {"0.00001",
                                       "18.038",
                                       "45.094",
                                       "4.81",
                                       "-3.85",
                                       "1",
                                       "1",
                                       "1",
                                       "0.02",
                                       "4.81",
                                       "-3.85",
                                       "1.0577",
                                       "17.33",
                                       "4.164",
                                       "0",
                                       "1",
                                       "0"};
            } else {
                payload.mPositional = {"0.00001",
                                       "40",
                                       "0.1",
                                       "3",
                                       "1",
                                       "1",
                                       "1",
                                       "1",
                                       "1",
                                       "1",
                                       "5",
                                       "-4.5",
                                       "1.1",
                                       "0.9",
                                       "0",
                                       "0",
                                       "0.02"};
            }
            logging::warning(
                context.mParentObject,
                "{}:{} {} default record uses documented Dynawo IEEE sample parameters with GridDyn's firing-lag choice; PSLF 16.1 defaults and trajectories are unverified",
                context.mFileName,
                recordLineNumber,
                sourceModelName);
        }
        payload.mIsSupported = !payload.mHasUnsupportedField &&
            prepareDydPayload(sourceModelName,
                              canonicalModelName,
                              payload.mPositional,
                              payload.mNormalized);
        if (sourceModelName == "wt3e" && header.size() > 5U) {
            payload.mIsSupported = false;
        }
        if (sourceModelName == "repc_a" && payload.mIsSupported) {
            if (header.size() == 8U) {
                payload.mNormalized.front() = header[5U];
            } else if (header.size() != 5U) {
                payload.mIsSupported = false;
            }
        }
        return payload;
    }

    bool handleWsccLoadRecord(DydLoadContext& context,
                              std::string_view sourceModelName,
                              std::string_view displayModelName,
                              const stringVec& header,
                              std::size_t recordLineNumber,
                              const DydPayload& payload)
    {
        const auto wsccScope = getDydWSCCLoadScope(sourceModelName);
        if (!wsccScope) {
            return false;
        }
        try {
            if (payload.mHasUnsupportedField) {
                throw InvalidParameterValue(std::string{displayModelName} +
                                            " contains an unsupported named parameter");
            }
            auto* simulation = dynamic_cast<GridDynSimulation*>(context.mParentObject->getRoot());
            if (simulation == nullptr) {
                throw InvalidParameterValue(std::string{displayModelName} +
                                            " requires a GridDynSimulation root");
            }
            const auto parameters = parseWSCCParameters(payload.mPositional, displayModelName);
            index_t selector = 0;
            if (*wsccScope != LoadTemplateScope::System) {
                selector = parseDydSelector(header[1], displayModelName);
                if ((*wsccScope == LoadTemplateScope::Area) &&
                    (simulation->findByUserID("area", selector) == nullptr)) {
                    throw InvalidParameterValue(std::string{displayModelName} + " area selector " +
                                                std::to_string(selector) + " was not found");
                }
                if (*wsccScope == LoadTemplateScope::Zone) {
                    if (selector > static_cast<index_t>(std::numeric_limits<int>::max())) {
                        throw InvalidParameterValue(std::string{displayModelName} +
                                                    " zone selector exceeds the supported range");
                    }
                    std::vector<GridBus*> buses;
                    simulation->getBusVector(buses);
                    const auto zone = static_cast<int>(selector);
                    if (std::ranges::none_of(buses, [zone](const GridBus* bus) {
                            return bus->zone == zone;
                        })) {
                        throw InvalidParameterValue(std::string{displayModelName} +
                                                    " zone selector " + std::to_string(selector) +
                                                    " was not found");
                    }
                }
                if ((*wsccScope == LoadTemplateScope::Bus) &&
                    (simulation->findByUserID("bus", selector) == nullptr)) {
                    throw InvalidParameterValue(std::string{displayModelName} + " bus selector " +
                                                std::to_string(selector) + " was not found");
                }
            }
            context.mWsccLoadTemplates.setTemplate(*wsccScope,
                                                   selector,
                                                   loads::makeWSCCLoadTemplate(parameters));
            context.mHasWsccLoadTemplates = true;
        }
        catch (const InvalidParameterValue& error) {
            std::string message{context.mFileName};
            message.push_back(':');
            message.append(std::to_string(recordLineNumber));
            message.append(" ").append(displayModelName).append(" selector ");
            message.append(header.size() > 1U ? header[1] : "<missing>");
            throw InvalidParameterValue(message, error);
        }
        return true;
    }

    bool handleWtgtARecord(DydLoadContext& context,
                           std::string_view displayModelName,
                           const stringVec& lineTokens,
                           std::size_t recordLineNumber,
                           const DydPayload& payload)
    {
        if (displayModelName != "WTGT_A") {
            return false;
        }
        if (!payload.mIsSupported) {
            addUnsupportedModel(context.mUnsupportedModels,
                                displayModelName,
                                lineTokens,
                                recordLineNumber);
            return true;
        }
        try {
            const auto params = gmlc::utilities::str2vector(payload.mPositional, kNullVal);
            if ((params.size() != 5U && params.size() != 6U) ||
                std::any_of(params.begin(), params.end(), [](double value) {
                    return !std::isfinite(value) || value == kNullVal;
                })) {
                throw InvalidParameterValue("WTGT_A requires five or six finite parameters");
            }
            const double turbineInertia = params[1];
            const double generatorInertia = params[2];
            const double totalInertia = turbineInertia + generatorInertia;
            const double initialSpeed = wtgtInitialSpeed(params);
            if (turbineInertia <= 0.0 || generatorInertia < 0.0 || !std::isfinite(totalInertia) ||
                totalInertia <= 0.0 || params[3] < 0.0 || initialSpeed <= 0.0) {
                throw InvalidParameterValue("WTGT_A has invalid inertia, damping, or speed");
            }

            stringVec shaftTokens = lineTokens;
            if (generatorInertia == 0.0 || params[4] <= 0.0) {
                shaftTokens[1] = "'WTDS'";
                shaftTokens.emplace_back(formatDydNumber(totalInertia));
                shaftTokens.emplace_back("0");
                shaftTokens.emplace_back(formatDydNumber(initialSpeed));
                if (params[0] > 0.0) {
                    shaftTokens.emplace_back(formatDydNumber(params[0]));
                }
                ++context.mSingleMassWtgtFallbacks.mCount;
                if (context.mSingleMassWtgtFallbacks.mFirstLine == 0U) {
                    context.mSingleMassWtgtFallbacks.mFirstLine = recordLineNumber;
                    context.mSingleMassWtgtFallbacks.mFirstBus = lineTokens[0];
                    context.mSingleMassWtgtFallbacks.mFirstMachine = lineTokens[2];
                }
            } else {
                shaftTokens[1] = "'WTDTA1'";
                shaftTokens.insert(shaftTokens.end(),
                                   payload.mNormalized.begin(),
                                   payload.mNormalized.end());
            }
            if (!detail::loadDyrModelRecord(context.mParentObject,
                                            shaftTokens,
                                            context.mDisableStabilizers,
                                            context.mZeroGainStabilizers)) {
                throw InvalidParameterValue("WTGT_A drivetrain component is unavailable");
            }
        }
        catch (const InvalidParameterValue& error) {
            std::string message{context.mFileName};
            message.push_back(':');
            message.append(std::to_string(recordLineNumber));
            message.append(" WTGT_A bus ").append(lineTokens[0]).append(" machine ");
            message.append(lineTokens.size() > 2U ? lineTokens[2] : "<missing>");
            throw InvalidParameterValue(message, error);
        }
        return true;
    }

    bool handleWt3tRecord(DydLoadContext& context,
                          std::string_view displayModelName,
                          const stringVec& lineTokens,
                          std::size_t recordLineNumber,
                          const DydPayload& payload)
    {
        if (displayModelName != "WT3T") {
            return false;
        }
        if (!payload.mIsSupported) {
            addUnsupportedModel(context.mUnsupportedModels,
                                displayModelName,
                                lineTokens,
                                recordLineNumber);
            return true;
        }
        try {
            const auto params = gmlc::utilities::str2vector(payload.mNormalized, kNullVal);
            if (params.size() != 8U || std::any_of(params.begin(), params.end(), [](double value) {
                    return !std::isfinite(value) || value == kNullVal;
                })) {
                throw InvalidParameterValue("WT3T requires eight finite parameters");
            }
            if (params[0] <= 0.0 || params[1] <= 0.0 || params[5] < 0.0 || params[5] >= 1.0) {
                throw InvalidParameterValue("WT3T has invalid wind speed or inertia data");
            }

            const double theta0 = (params[0] > 1.0) ?
                (params[4] / 0.75) * (1.0 - (1.0 / (params[0] * params[0]))) :
                0.0;
            stringVec aeroTokens = lineTokens;
            aeroTokens[1] = "'WTARA1'";
            aeroTokens.emplace_back(payload.mNormalized[3U]);
            aeroTokens.emplace_back(formatDydNumber(theta0));
            if (!detail::loadDyrModelRecord(context.mParentObject,
                                            aeroTokens,
                                            context.mDisableStabilizers,
                                            context.mZeroGainStabilizers)) {
                throw InvalidParameterValue("WT3T aerodynamic component is unavailable");
            }

            stringVec shaftTokens = lineTokens;
            if (params[5] == 0.0) {
                shaftTokens[1] = "'WTDS'";
                shaftTokens.emplace_back(payload.mNormalized[1U]);
                shaftTokens.emplace_back(payload.mNormalized[2U]);
                shaftTokens.emplace_back("1");
            } else {
                shaftTokens[1] = "'WTDTA1'";
                shaftTokens.emplace_back(payload.mNormalized[1U]);
                shaftTokens.emplace_back(payload.mNormalized[2U]);
                shaftTokens.emplace_back(payload.mNormalized[5U]);
                shaftTokens.emplace_back(payload.mNormalized[6U]);
                shaftTokens.emplace_back(payload.mNormalized[7U]);
            }
            if (!detail::loadDyrModelRecord(context.mParentObject,
                                            shaftTokens,
                                            context.mDisableStabilizers,
                                            context.mZeroGainStabilizers)) {
                throw InvalidParameterValue("WT3T shaft component is unavailable");
            }
        }
        catch (const InvalidParameterValue& error) {
            std::string message{context.mFileName};
            message.push_back(':');
            message.append(std::to_string(recordLineNumber));
            message.append(" WT3T bus ").append(lineTokens[0]).append(" machine ");
            message.append(lineTokens.size() > 2U ? lineTokens[2] : "<missing>");
            throw InvalidParameterValue(message, error);
        }
        return true;
    }

    void loadDirectDydRecord(DydLoadContext& context,
                             std::string_view sourceModelName,
                             std::string_view canonicalModelName,
                             std::string_view displayModelName,
                             const stringVec& lineTokens,
                             std::size_t recordLineNumber,
                             const DydPayload& payload)
    {
        auto modelTokens = lineTokens;
        const bool directModel = isDydDirectModel(canonicalModelName);
        if (payload.mIsSupported && directModel) {
            if (sourceModelName == "ieeeg1") {
                modelTokens.emplace_back("0");
                modelTokens.emplace_back("'1'");
            }
            modelTokens.insert(modelTokens.end(),
                               payload.mNormalized.begin(),
                               payload.mNormalized.end());
        }
        try {
            if (!payload.mIsSupported || !directModel ||
                !detail::loadDyrModelRecord(context.mParentObject,
                                            modelTokens,
                                            context.mDisableStabilizers,
                                            context.mZeroGainStabilizers,
                                            sourceModelName == "wt3p")) {
                addUnsupportedModel(context.mUnsupportedModels,
                                    displayModelName,
                                    lineTokens,
                                    recordLineNumber);
            }
        }
        catch (const InvalidParameterValue& error) {
            std::string message{context.mFileName};
            message.push_back(':');
            message.append(std::to_string(recordLineNumber));
            message.append(" ").append(displayModelName).append(" bus ");
            message.append(lineTokens.empty() ? "<missing>" : lineTokens[0]);
            message.append(" machine ");
            message.append(lineTokens.size() > 2U ? lineTokens[2] : "<missing>");
            throw InvalidParameterValue(message, error);
        }
    }

    void loadSharedPlant(DydLoadContext& context, const DydInputRecord& record)
    {
        const auto field = [](const std::string& token) {
            return gmlc::utilities::stringOps::removeQuotes(token);
        };
        const auto number = [&field](const std::string& token) {
            const auto value = field(token);
            char* end = nullptr;
            const double parsed = std::strtod(value.c_str(), &end);
            if (end == value.c_str() || end != value.c_str() + value.size() ||
                !std::isfinite(parsed)) {
                throw InvalidParameterValue("invalid numeric field '" + value + "'");
            }
            return parsed;
        };
        const auto integer = [&number](const std::string& token) {
            const auto value = number(token);
            if (value < 0 || value >= kNullLocation || std::floor(value) != value) {
                throw InvalidParameterValue("invalid integer field '" + token + "'");
            }
            return static_cast<index_t>(value);
        };
        try {
            const auto& header = record.mHeader;
            if (header.size() != 17 || header[8] != "!" || header[9] != "!") {
                throw InvalidParameterValue(
                    "expected regulated bus and two-terminal measurement branch");
            }
            auto* network = dynamic_cast<GridArea*>(context.mParentObject->getRoot());
            if (network == nullptr) {
                throw InvalidParameterValue("missing static network");
            }
            const auto regulatedID = integer(header[5]);
            const auto fromID = integer(header[10]);
            const auto toID = integer(header[13]);
            const auto circuit = integer(header[16]);
            if (regulatedID != fromID || fromID == toID) {
                throw InvalidParameterValue(
                    "expected the regulated bus at the metered end of the branch");
            }
            auto* regulated = dynamic_cast<GridBus*>(network->findByUserID("bus", regulatedID));
            if (regulated == nullptr) {
                throw InvalidParameterValue("regulated bus was not found");
            }

            const auto rawPayload = gmlc::utilities::stringOps::splitlineQuotes(
                record.mPayloadText,
                " \t\n,/",
                gmlc::utilities::stringOps::default_quote_chars,
                gmlc::utilities::stringOps::delimiter_compression::on);
            stringVec payload;
            REPCB::Parameters parameters;
            for (const auto& token : rawPayload) {
                if (gmlc::utilities::convertToLowerCase(token).starts_with("mva=")) {
                    parameters.mvaBase = number(token.substr(4));
                } else if (!token.empty() && !token.starts_with('#')) {
                    payload.push_back(token);
                }
            }
            constexpr std::size_t plantFields = 29;
            constexpr std::size_t deviceFields = 5;
            if (payload.size() < plantFields + deviceFields ||
                (payload.size() - plantFields) % deviceFields != 0) {
                throw InvalidParameterValue(
                    "expected 29 plant fields followed by one or more device groups");
            }
            const auto flag = [&integer, &payload](std::size_t index) {
                const auto value = integer(payload[index]);
                if (value > 1) {
                    throw InvalidParameterValue("unsupported flag value '" + payload[index] + "'");
                }
                return value != 0;
            };
            parameters.tfltr = number(payload[0]);
            parameters.kp = number(payload[1]);
            parameters.ki = number(payload[2]);
            parameters.tft = number(payload[3]);
            parameters.tfv = number(payload[4]);
            parameters.voltageControl = flag(5);
            parameters.vfrz = number(payload[6]);
            parameters.rc = number(payload[7]);
            parameters.xc = number(payload[8]);
            parameters.kc = number(payload[9]);
            parameters.lineDropCompensation = flag(10);
            parameters.emax = number(payload[11]);
            parameters.emin = number(payload[12]);
            parameters.dbd = number(payload[13]);
            parameters.qmax = number(payload[14]);
            parameters.qmin = number(payload[15]);
            parameters.kpg = number(payload[16]);
            parameters.kig = number(payload[17]);
            parameters.tp = number(payload[18]);
            parameters.fdbd1 = number(payload[19]);
            parameters.fdbd2 = number(payload[20]);
            parameters.femax = number(payload[21]);
            parameters.femin = number(payload[22]);
            parameters.pmax = number(payload[23]);
            parameters.pmin = number(payload[24]);
            parameters.tlag = number(payload[25]);
            parameters.ddn = number(payload[26]);
            parameters.dup = number(payload[27]);
            parameters.frequencyControl = flag(28);

            std::vector<REPCB::Device> devices;
            std::vector<RenewableGenerator*> generators;
            for (std::size_t index = plantFields; index < payload.size(); index += deviceFields) {
                const auto busID = field(payload[index]);
                const auto machine = field(payload[index + 1]);
                auto* gen = dynamic_cast<RenewableGenerator*>(
                    detail::findDynamicGenerator(network, busID, machine));
                if (gen == nullptr || std::ranges::find(generators, gen) != generators.end()) {
                    std::string message{"missing or repeated renewable device at bus "};
                    message.append(busID).append(" machine ").append(machine);
                    throw InvalidParameterValue(message);
                }
                generators.push_back(gen);
                devices.push_back({.kw = number(payload[index + 2]),
                                   .kz = number(payload[index + 3]),
                                   .tw = number(payload[index + 4])});
            }
            const std::string name = "REPCB_" + field(header[1]) + "_" + field(header[4]);
            if (network->find(name) != nullptr) {
                throw InvalidParameterValue("duplicate plant controller " + name);
            }
            // Stage all bindings before registering the plant or changing any generator.
            for (const auto* generator : generators) {
                generator->validateSharedPlantController();
            }
            std::vector<std::string> plantNames(generators.size(), name);
            auto plant = std::make_unique<REPCB>(name);
            plant->configure(*regulated, toID, circuit, parameters, std::move(devices));
            network->add(plant.get());
            [[maybe_unused]] auto* areaOwnedPlant = plant.release();
            index_t deviceIndex = 0;
            for (auto* generator : generators) {
                generator->setSharedPlantController(std::move(plantNames[deviceIndex]),
                                                    deviceIndex);
                ++deviceIndex;
            }
        }
        catch (const InvalidParameterValue& error) {
            throw InvalidParameterValue(context.mFileName + ":" +
                                            std::to_string(record.mLineNumber) + " REPC_B bus " +
                                            field(record.mHeader[1]),
                                        error);
        }
    }

    void processDydRecord(DydLoadContext& context, const DydInputRecord& record)
    {
        const auto sourceModelName = gmlc::utilities::convertToLowerCase(
            gmlc::utilities::stringOps::removeQuotes(record.mHeader[0]));
        if (sourceModelName == "repc_b") {
            context.mSharedPlantRecords.push_back(record);
            return;
        }
        const auto canonicalModelName = canonicalDydModelName(sourceModelName);
        const auto displayModelName = gmlc::utilities::convertToUpperCase(sourceModelName);
        const bool directModel = isDydDirectModel(canonicalModelName);
        auto busToken = gmlc::utilities::stringOps::removeQuotes(record.mHeader[1]);
        int busNumber = 0;
        const auto busNumberResult =
            std::from_chars(busToken.data(), busToken.data() + busToken.size(), busNumber);
        const bool hasNumericBus = (busNumberResult.ec == std::errc{}) &&
            (busNumberResult.ptr == busToken.data() + busToken.size());
        const auto* simulation = dynamic_cast<const GridDynSimulation*>(context.mParentObject);
        if (simulation == nullptr) {
            simulation = dynamic_cast<const GridDynSimulation*>(context.mParentObject->getRoot());
        }
        const auto* const network = (simulation != nullptr) ?
            static_cast<const GridArea*>(simulation) :
            dynamic_cast<const GridArea*>(context.mParentObject->getRoot());
        bool busResolved = hasNumericBus && (network != nullptr) &&
            (network->findByUserID("bus", busNumber) != nullptr);
        if (!busResolved && network != nullptr) {
            // PSLF DYD records retain the bus name as well as the model-file
            // bus number. The latter need not equal the static network's
            // external bus ID, notably when a SAVE database was renumbered.
            auto busName = gmlc::utilities::stringOps::removeQuotes(record.mHeader[2]);
            gmlc::utilities::stringOps::trimString(busName);
            const auto normalizedBusName = gmlc::utilities::convertToLowerCase(busName);
            std::vector<GridBus*> buses;
            network->getBusVector(buses);
            for (auto* candidate : buses) {
                auto candidateName = candidate->getName();
                gmlc::utilities::stringOps::trimString(candidateName);
                const auto normalizedCandidateName =
                    gmlc::utilities::convertToLowerCase(candidateName);
                const bool exactNameMatch = normalizedCandidateName == normalizedBusName;
                const bool generatedSuffixMatch =
                    normalizedCandidateName.starts_with(normalizedBusName) &&
                    (normalizedCandidateName.size() > normalizedBusName.size() + 1U) &&
                    (normalizedCandidateName[normalizedBusName.size()] == '-') &&
                    std::all_of(normalizedCandidateName.begin() +
                                    static_cast<std::ptrdiff_t>(normalizedBusName.size() + 1U),
                                normalizedCandidateName.end(),
                                [](unsigned char character) {
                                    return std::isdigit(character) != 0;
                                });
                if (exactNameMatch || generatedSuffixMatch) {
                    busToken = std::to_string(candidate->getUserID());
                    busResolved = true;
                    break;
                }
            }
        }
        if (directModel && !busResolved) {
            std::string message = context.mFileName + ":" + std::to_string(record.mLineNumber) +
                " " + displayModelName + " cannot match DYD bus " + record.mHeader[1] + " named '" +
                record.mHeader[2] + "' to the static network for machine " +
                gmlc::utilities::stringOps::removeQuotes(record.mHeader[4]);
            if (network != nullptr) {
                std::vector<GridBus*> buses;
                network->getBusVector(buses);
                message += "; static network exposes " + std::to_string(buses.size()) + " bus(es)";
                const auto appendCandidate = [&message, &buses](std::size_t index) {
                    if (index < buses.size()) {
                        message += "; static bus index " + std::to_string(index) + " is " +
                            std::to_string(buses[index]->getUserID()) + " ('" +
                            buses[index]->getName() + "')";
                    }
                };
                if (busNumber > 0) {
                    appendCandidate(static_cast<std::size_t>(busNumber - 1));
                }
                appendCandidate(static_cast<std::size_t>(std::max(busNumber, 0)));
            }
            throw InvalidParameterValue(message);
        }
        const stringVec lineTokens{std::move(busToken),
                                   "'" + gmlc::utilities::convertToUpperCase(canonicalModelName) +
                                       "'",
                                   gmlc::utilities::stringOps::removeQuotes(record.mHeader[4])};
        if (isDydIgnoredNonessentialModel(sourceModelName)) {
            addUnsupportedModel(context.mIgnoredNonessentialModels,
                                displayModelName,
                                lineTokens,
                                record.mLineNumber);
            return;
        }

        const auto rawPayload = gmlc::utilities::stringOps::splitlineQuotes(
            record.mPayloadText,
            " \t\n,/",
            gmlc::utilities::stringOps::default_quote_chars,
            gmlc::utilities::stringOps::delimiter_compression::on);
        const auto payload = prepareDydRecordPayload(context,
                                                     sourceModelName,
                                                     canonicalModelName,
                                                     record.mHeader,
                                                     lineTokens,
                                                     record.mLineNumber,
                                                     rawPayload);
        if (handleWsccLoadRecord(context,
                                 sourceModelName,
                                 displayModelName,
                                 record.mHeader,
                                 record.mLineNumber,
                                 payload) ||
            handleWtgtARecord(context, displayModelName, lineTokens, record.mLineNumber, payload) ||
            handleWt3tRecord(context, displayModelName, lineTokens, record.mLineNumber, payload)) {
            return;
        }
        loadDirectDydRecord(context,
                            sourceModelName,
                            canonicalModelName,
                            displayModelName,
                            lineTokens,
                            record.mLineNumber,
                            payload);
        // PowerWorld also emits outflag=1 on records with Q limits spanning
        // zero. Recognize the absolute voltage limit form when both the flag
        // and the positive lower limit distinguish it from those records.
        if (sourceModelName == "repc_a" && payload.mIsSupported &&
            payload.mPositional.size() > 30U &&
            isDydParameterValue(payload.mPositional[30U], 1.0) &&
            std::strtod(payload.mPositional[16U].c_str(), nullptr) > 0.0) {
            context.mPlantVoltageOutputs.emplace_back(record.mLineNumber, lineTokens);
        }
    }

    void logDydLoadSummary(DydLoadContext& context)
    {
        auto* parentObject = context.mParentObject;
        const auto& fileName = context.mFileName;
        if (!context.mIgnoredNonessentialModels.empty()) {
            std::string message = fileName +
                ": ignored nonessential DYD models (not loaded into the dynamic system):";
            for (const auto& [modelName, summary] : context.mIgnoredNonessentialModels) {
                message += "\n  " + modelName + " (warning): " + std::to_string(summary.mCount) +
                    " record(s); first at line " + std::to_string(summary.mFirstLine) + ", bus " +
                    summary.mFirstBus + " machine " + summary.mFirstMachine;
            }
            parentObject->log(parentObject, PrintLevel::WARNING, message);
        }
        if (context.mIgnoredIeeestTdelay.mCount > 0U) {
            const auto& summary = context.mIgnoredIeeestTdelay;
            const std::string message = fileName +
                ": ignored nonzero or invalid PSLF IEEEST Tdelay values (time delay is not modeled): " +
                std::to_string(summary.mCount) + " record(s); first at line " +
                std::to_string(summary.mFirstLine) + ", bus " + summary.mFirstBus + " machine " +
                summary.mFirstMachine + ", Tdelay=" + summary.mFirstValue;
            parentObject->log(parentObject, PrintLevel::WARNING, message);
        }
        if (context.mIgnoredIeeet1Spdmlt.mCount > 0U) {
            const auto& summary = context.mIgnoredIeeet1Spdmlt;
            const std::string message = fileName +
                ": ignored nonzero or invalid PSLF IEEET1 Spdmlt values (speed multiplier is not "
                "modeled): " +
                std::to_string(summary.mCount) + " record(s); first at line " +
                std::to_string(summary.mFirstLine) + ", bus " + summary.mFirstBus + " machine " +
                summary.mFirstMachine + ", Spdmlt=" + summary.mFirstValue;
            parentObject->log(parentObject, PrintLevel::WARNING, message);
        }
        if (context.mIgnoredDcExciterSelectors.mCount > 0U) {
            const auto& summary = context.mIgnoredDcExciterSelectors;
            const std::string message = fileName +
                ": ignored nondefault PSLF ESDC1A/ESDC2A UEL or exclim selectors (those inputs "
                "are not modeled): " +
                std::to_string(summary.mCount) + " record(s); first at line " +
                std::to_string(summary.mFirstLine) + ", bus " + summary.mFirstBus + " machine " +
                summary.mFirstMachine + ", " + summary.mFirstValue;
            parentObject->log(parentObject, PrintLevel::WARNING, message);
        }
        if (context.mIgnoredEsac1aSpdmlt.mCount > 0U) {
            const auto& summary = context.mIgnoredEsac1aSpdmlt;
            const std::string message = fileName +
                ": ignored nonzero or invalid PSLF ESAC1A Spdmlt values (generator-speed output "
                "scaling is not modeled): " +
                std::to_string(summary.mCount) + " record(s); first at line " +
                std::to_string(summary.mFirstLine) + ", bus " + summary.mFirstBus + " machine " +
                summary.mFirstMachine + ", Spdmlt=" + summary.mFirstValue;
            parentObject->log(parentObject, PrintLevel::WARNING, message);
        }
        if (context.mSingleMassWtgtFallbacks.mCount > 0U) {
            const auto& summary = context.mSingleMassWtgtFallbacks;
            const std::string message = fileName +
                ": WTGT_A records with Hg=0 or KShaft<=0 were loaded as the documented single-mass "
                "WTDS form: " +
                std::to_string(summary.mCount) + " record(s); first at line " +
                std::to_string(summary.mFirstLine) + ", bus " + summary.mFirstBus + " machine " +
                summary.mFirstMachine;
            parentObject->log(parentObject, PrintLevel::WARNING, message);
        }
        if (!context.mUnsupportedModels.empty()) {
            std::string message = fileName + ": unsupported DYD models:";
            for (const auto& [modelName, summary] : context.mUnsupportedModels) {
                message += "\n  " + modelName + ": " + std::to_string(summary.mCount) +
                    " record(s); first at line " + std::to_string(summary.mFirstLine) + ", bus " +
                    summary.mFirstBus + " machine " + summary.mFirstMachine;
            }
            throw InvalidParameterValue(message);
        }
        if (context.mHasWsccLoadTemplates) {
            if (auto* simulation = dynamic_cast<GridDynSimulation*>(parentObject->getRoot());
                simulation != nullptr) {
                applyLoadTemplatesFromReader(*simulation, context.mWsccLoadTemplates);
            }
        }
        if (context.mDisableStabilizers) {
            parentObject->log(parentObject,
                              PrintLevel::SUMMARY,
                              "DYD diagnostic: set zero output gain on " +
                                  std::to_string(context.mZeroGainStabilizers) +
                                  " stabilizer model records");
        }
    }
}  // namespace

void loadDyd(CoreObject* parentObject,
             const std::string& fileName,
             const BasicReaderInfo& /*readerOptions*/)
{
    const auto* simulation = dynamic_cast<const GridDynSimulation*>(parentObject->getRoot());
    const bool disableStabilizers =
        (simulation != nullptr) && simulation->isFlagSet(DISABLE_STABILIZERS_FOR_DIAGNOSTICS);
    auto file = openInputFile(fileName);

    warnIfStaticNetworkMissing(parentObject, "DYD", fileName);
    const auto inputLines = readDydInputLines(file);
    DydLoadContext context{parentObject, fileName, disableStabilizers};
    std::size_t lineIndex = 0U;
    bool inOutOfServiceModels = false;
    while (true) {
        auto record = nextDydInputRecord(inputLines, lineIndex, inOutOfServiceModels);
        if (!record) {
            break;
        }
        processDydRecord(context, *record);
    }
    logDydLoadSummary(context);
    for (const auto& [line, tokens] : context.mPlantVoltageOutputs) {
        auto* device = dynamic_cast<RenewableGenerator*>(
            detail::findDynamicGenerator(parentObject, tokens[0], tokens[2]));
        auto* plant =
            device == nullptr ? nullptr : dynamic_cast<REPCA1*>(device->find("plant_control"));
        auto* control =
            device == nullptr ? nullptr : dynamic_cast<REECA1*>(device->find("electrical_control"));
        if (plant == nullptr || control == nullptr || control->get("qflag") == 0.0) {
            throw InvalidParameterValue(
                fileName + ":" + std::to_string(line) +
                " REPC_A voltage output requires a renewable electrical voltage loop");
        }
        plant->useAbsoluteVoltageOutputLimits();
        control->usePlantVoltageReference();
    }
    for (const auto& record : context.mSharedPlantRecords) {
        loadSharedPlant(context, record);
    }
}
}  // namespace griddyn
