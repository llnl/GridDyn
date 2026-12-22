/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "utilities/GridRandom.h"
#include "utilities/functionInterpreter.h"
#include "utilities/logger.h"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <iterator>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

TEST(FunctionInterpreterTests, ConstantsAndFunctionArities)
{
    EXPECT_DOUBLE_EQ(evalFunction("PI"), std::numbers::pi);
    EXPECT_DOUBLE_EQ(evalFunction("inf"), 1e48);
    EXPECT_TRUE(std::isnan(evalFunction("nan")));
    EXPECT_TRUE(std::isnan(evalFunction("unknown")));
    ASSERT_NE(get0ArgFunction("pi"), nullptr);
    EXPECT_DOUBLE_EQ(get0ArgFunction("pi")(), std::numbers::pi);

    EXPECT_DOUBLE_EQ(evalFunction("sign", -3.0), -1.0);
    EXPECT_DOUBLE_EQ(evalFunction("sign", 0.0), 0.0);
    EXPECT_DOUBLE_EQ(evalFunction("sign", 3.0), 1.0);
    EXPECT_DOUBLE_EQ(evalFunction("dec", -1.25), -0.25);
    EXPECT_DOUBLE_EQ(evalFunction("ceil", 1.25), 2.0);
    EXPECT_DOUBLE_EQ(evalFunction("floor", 1.25), 1.0);
    EXPECT_DOUBLE_EQ(evalFunction("round", 1.75), 2.0);
    EXPECT_DOUBLE_EQ(evalFunction("trunc", -1.75), -1.0);
    EXPECT_DOUBLE_EQ(evalFunction("erf", 0.0), 0.0);
    EXPECT_DOUBLE_EQ(evalFunction("erfc", 0.0), 1.0);
    EXPECT_DOUBLE_EQ(evalFunction("HYPOT", 3.0, 4.0), 5.0);
    EXPECT_DOUBLE_EQ(evalFunction("max", 3.0, 4.0), 4.0);
    EXPECT_DOUBLE_EQ(evalFunction("min", 3.0, 4.0), 3.0);
    EXPECT_DOUBLE_EQ(evalFunction("clamp", 4.0, 0.0, 2.0), 2.0);
    EXPECT_DOUBLE_EQ(evalFunction("max", 3.0, 4.0, 2.0), 4.0);
    EXPECT_DOUBLE_EQ(evalFunction("min", 3.0, 4.0, 2.0), 2.0);
    EXPECT_DOUBLE_EQ(evalFunction("median", 8.0, -2.0, 6.0), 6.0);
    EXPECT_DOUBLE_EQ(evalFunction("sum", 1.0, 2.0, 3.0), 6.0);
    EXPECT_DOUBLE_EQ(evalFunction("product", 2.0, 3.0, 4.0), 24.0);
    EXPECT_DOUBLE_EQ(evalFunction("mag", 2.0, 3.0, 6.0), 7.0);

    EXPECT_TRUE(isFunctionName("clamp", FunctionType::ARG3));
    EXPECT_FALSE(isFunctionName("clamp", FunctionType::ARG2));
    EXPECT_TRUE(isFunctionName("pi", FunctionType::NO_ARGS));
    EXPECT_TRUE(isPureFunction("SIN"));
    EXPECT_FALSE(isPureFunction("RANDN"));
    EXPECT_FALSE(isPureFunction("unknown"));
    EXPECT_EQ(get0ArgFunction("sin"), nullptr);
    EXPECT_EQ(get1ArgFunction("unknown"), nullptr);
    EXPECT_EQ(get2ArgFunction("unknown"), nullptr);
    EXPECT_EQ(get3ArgFunction("unknown"), nullptr);
    EXPECT_TRUE(std::isnan(evalFunction("unknown", 1.0)));
    EXPECT_TRUE(std::isnan(evalFunction("unknown", 1.0, 2.0)));
    EXPECT_TRUE(std::isnan(evalFunction("unknown", 1.0, 2.0, 3.0)));
}

TEST(FunctionInterpreterTests, InversesAndDerivatives)
{
    constexpr double input = 0.4;
    constexpr double step = 1e-5;
    for (const auto* name :
         {"sin",  "cos",  "tan",   "sinh", "cosh", "tanh",  "abs",  "asin", "acos", "atan", "sqrt",
          "cbrt", "pow2", "pow10", "log",  "ln",   "log10", "log2", "exp",  "exp2", "none"}) {
        SCOPED_TRACE(name);
        const auto function = get1ArgFunction(name);
        const auto inverse = getInverse1ArgFunction(name);
        const auto derivative = getDerivative1ArgFunction(name);
        ASSERT_NE(function, nullptr);
        ASSERT_NE(inverse, nullptr);
        ASSERT_NE(derivative, nullptr);
        const auto slope = (function(input + step) - function(input - step)) / (2.0 * step);
        EXPECT_NEAR(inverse(function(input)), input, 1e-12);
        EXPECT_NEAR(derivative(input), slope, 1e-7);
    }
    EXPECT_EQ(getInverse1ArgFunction("unknown"), nullptr);
    EXPECT_EQ(getDerivative1ArgFunction("unknown"), nullptr);
    EXPECT_DOUBLE_EQ(getDerivative1ArgFunction("abs")(-1.0), -1.0);
}

TEST(FunctionInterpreterTests, VectorStatisticsAndProducts)
{
    const std::vector<double> values{-2.0, 1.0, 4.0, 3.0};
    const std::vector<double> weights{1.0, 2.0, 3.0, 4.0};
    EXPECT_DOUBLE_EQ(evalFunction("sum", values), 6.0);
    EXPECT_DOUBLE_EQ(evalFunction("max", values), 4.0);
    EXPECT_DOUBLE_EQ(evalFunction("min", values), -2.0);
    EXPECT_DOUBLE_EQ(evalFunction("absmax", values), 4.0);
    EXPECT_DOUBLE_EQ(evalFunction("absmin", values), 1.0);
    EXPECT_DOUBLE_EQ(evalFunction("product", values), -24.0);
    EXPECT_DOUBLE_EQ(evalFunction("avg", values), 1.5);
    EXPECT_DOUBLE_EQ(evalFunction("median", values), 2.0);
    EXPECT_DOUBLE_EQ(evalFunction("median", std::vector<double>{9.0, 3.0, 1.0}), 3.0);
    EXPECT_DOUBLE_EQ(evalFunction("median", std::vector<double>{}), 0.0);
    EXPECT_DOUBLE_EQ(evalFunction("stdev", std::vector<double>{2.0, 2.0, 2.0}), 0.0);
    EXPECT_DOUBLE_EQ(evalFunction("vecprod", values, weights), 24.0);
    EXPECT_TRUE(isFunctionName("sum", FunctionType::VECT_ARG));
    EXPECT_TRUE(isFunctionName("vecprod", FunctionType::VECT_ARG2));
    EXPECT_EQ(getArrayFunction("unknown"), nullptr);
    EXPECT_EQ(get2ArrayFunction("unknown"), nullptr);
    EXPECT_TRUE(std::isnan(evalFunction("unknown", values)));
    EXPECT_TRUE(std::isnan(evalFunction("unknown", values, weights)));
}

TEST(GridRandomTests, SeededDistributionsMatchStandardLibrary)
{
    using utilities::GridRandom;
    using Distribution = GridRandom::DistributionType;
    const auto previousSeed = GridRandom::getSeed();
    constexpr unsigned int seed = 12345;
    constexpr double first = 2.0;
    constexpr double second = 4.0;

    const auto check = [](Distribution type, auto defaultDistribution, auto parameterDistribution) {
        SCOPED_TRACE(static_cast<int>(type));
        // Use the same deterministic sequence for the reference engine and GridRandom.
        // NOLINTNEXTLINE(bugprone-random-generator-seed,cert-msc32-c,cert-msc51-cpp)
        std::mt19937 engine(seed);
        GridRandom::setSeed(seed);
        EXPECT_DOUBLE_EQ(GridRandom::randNumber(type), defaultDistribution(engine));

        // NOLINTNEXTLINE(bugprone-random-generator-seed,cert-msc32-c,cert-msc51-cpp)
        engine.seed(seed);
        GridRandom::setSeed(seed);
        parameterDistribution.reset();
        EXPECT_DOUBLE_EQ(GridRandom::randNumber(type, first, second),
                         parameterDistribution(engine));

        // NOLINTNEXTLINE(bugprone-random-generator-seed,cert-msc32-c,cert-msc51-cpp)
        engine.seed(seed);
        GridRandom::setSeed(seed);
        parameterDistribution.reset();
        GridRandom generator(type, first, second);
        EXPECT_EQ(generator.getDistribution(), type);
        EXPECT_DOUBLE_EQ(generator.generate(), parameterDistribution(engine));
    };
    check(Distribution::UNIFORM,
          std::uniform_real_distribution<double>{},
          std::uniform_real_distribution<double>{first, second});
    check(Distribution::NORMAL,
          std::normal_distribution<double>{},
          std::normal_distribution<double>{first, second});
    check(Distribution::EXPONENTIAL,
          std::exponential_distribution<double>{},
          std::exponential_distribution<double>{1.0 / first});
    check(Distribution::LOGNORMAL,
          std::lognormal_distribution<double>{},
          std::lognormal_distribution<double>{first, second});
    check(Distribution::EXTREME_VALUE,
          std::extreme_value_distribution<double>{},
          std::extreme_value_distribution<double>{first, second});
    check(Distribution::GAMMA,
          std::gamma_distribution<double>{},
          std::gamma_distribution<double>{first, second});
    check(Distribution::UNIFORM_INT,
          std::uniform_int_distribution<int>{},
          std::uniform_int_distribution<int>{2, 4});

    EXPECT_DOUBLE_EQ(GridRandom::randNumber(Distribution::CONSTANT), 0.0);
    EXPECT_DOUBLE_EQ(GridRandom::randNumber(Distribution::CONSTANT, 2.5, 0.0), 2.5);
    GridRandom constant("CONST", 3.0);
    EXPECT_DOUBLE_EQ(constant(), 3.0);
    constant.setParameters(5.0);
    EXPECT_EQ(constant.getNewValues(3), (std::vector<double>{5.0, 5.0, 5.0}));
    EXPECT_EQ(constant.getPair(), (std::pair<double, double>{5.0, 5.0}));
    EXPECT_EQ(GridRandom("GAUSSIAN").getDistribution(), Distribution::NORMAL);

    const auto uniform = evalFunction("rand");
    EXPECT_GE(uniform, 0.0);
    EXPECT_LT(uniform, 1.0);
    EXPECT_TRUE(std::isfinite(evalFunction("randn")));
    EXPECT_GE(evalFunction("randexp"), 0.0);
    EXPECT_GT(evalFunction("randlogn"), 0.0);
    EXPECT_TRUE(std::isfinite(evalFunction("randn", first, second)));
    EXPECT_GE(evalFunction("randexp", first, second), 0.0);
    EXPECT_GT(evalFunction("randlogn", first, second), 0.0);
    EXPECT_DOUBLE_EQ(evalFunction("randint", 7.0, 7.0), 7.0);
    EXPECT_TRUE(std::isfinite(evalFunction("randexval", first, second)));
    EXPECT_GT(evalFunction("randgamma", first, second), 0.0);
    GridRandom::setSeed(previousSeed);
}

TEST(LoggerTests, FileLoggingHonorsLevelsAndHalt)
{
    const std::filesystem::path path{"library_logger_test.log"};
    {
        helics::Logger logger;
        EXPECT_FALSE(logger.isRunning());
        logger.openFile(path.string());
        logger.log(1, "halted before start");
        logger.startLogging(-1, 6);
        EXPECT_TRUE(logger.isRunning());
        for (int level = 0; level <= 6; ++level) {
            logger.log(level, "level " + std::to_string(level));
        }
        logger.changeLevels(-1, 2);
        logger.log(2, "warning retained");
        logger.log(3, "filtered message");
        logger.haltLogging();
        EXPECT_FALSE(logger.isRunning());
        logger.log(0, "halted after stop");
        logger.startLogging();
        logger.log(0, "restarted");
        logger.flush();
    }
    std::ifstream input(path);
    const std::string contents((std::istreambuf_iterator<char>(input)),
                               std::istreambuf_iterator<char>{});
    input.close();
    for (int level = 0; level <= 6; ++level) {
        EXPECT_NE(contents.find("level " + std::to_string(level)), std::string::npos);
    }
    EXPECT_NE(contents.find("warning retained"), std::string::npos);
    EXPECT_NE(contents.find("restarted"), std::string::npos);
    EXPECT_EQ(contents.find("halted"), std::string::npos);
    EXPECT_EQ(contents.find("filtered message"), std::string::npos);
    EXPECT_TRUE(std::filesystem::remove(path));

    helics::LoggerNoThread directLogger;
    directLogger.startLogging(-1, -1);
    EXPECT_TRUE(directLogger.isRunning());
    directLogger.changeLevels(-1, -1);
    directLogger.log(3, "discarded");
    directLogger.flush();
}
