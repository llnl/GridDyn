/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// test case for CoreObject object

#include "../gtestHelper.h"
#include "fileInput/ReaderInfo.h"
#include "fileInput/fileInput.h"
#include "fileInput/readElement.h"
#include "fileInput/readElementFile.h"
#include "formatInterpreters/XmlReaderElement.h"
#include "griddyn/GridBus.h"
#include "griddyn/Link.h"
#include "griddyn/Relay.h"
#include "griddyn/events/Event.h"
#include "griddyn/gridDynDefinitions.hpp"
#include "griddyn/loads/ZipLoad.h"
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <string_view>

static constexpr std::string_view xmlTestDirectory{GRIDDYN_TEST_DIRECTORY "/xml_tests/"};

static std::string makeXmlTestPath(std::string_view fileName)
{
    return std::string{xmlTestDirectory} + std::string{fileName};
}
using namespace griddyn;

TEST(ReaderInfoTests, ConfigurationAttributesAndChildElementsSelectReaderOptions)
{
    struct ConfigurationGuard {
        int print = readerConfig::printMode;
        readerConfig::MatchType matching = readerConfig::defMatchType;
        ~ConfigurationGuard()
        {
            readerConfig::printMode = print;
            readerConfig::defMatchType = matching;
        }
    } guard;
    auto xml = std::make_shared<XmlReaderElement>();
    ASSERT_TRUE(xml->parse(R"(<simulation><configuration matching="exact" printlevel="none"/>
        </simulation>)"));
    std::shared_ptr<ReaderElement> root = xml;
    ReaderInfo info;
    readConfigurationFields(root, info);
    EXPECT_EQ(readerConfig::defMatchType, readerConfig::MatchType::STRICT_CASE_MATCH);
    EXPECT_EQ(readerConfig::printMode, READER_NO_PRINT);
    ASSERT_TRUE(xml->parse(R"(<simulation><configuration><match_type>any</match_type>
        <printlevel>summary</printlevel></configuration></simulation>)"));
    readConfigurationFields(root, info);
    EXPECT_EQ(readerConfig::defMatchType, readerConfig::MatchType::ANY_CASE_MATCH);
    EXPECT_EQ(readerConfig::printMode, READER_SUMMARY_PRINT);
    EXPECT_EQ(root->getName(), "simulation");
}

TEST(ReaderInfoTests, CsvSectionsResolveNamedAndNumberedTerminalsAndRelayEndpoints)
{
    GridDynSimulation simulation;
    ReaderInfo info;
    const std::string file = GRIDDYN_TEST_DIRECTORY "/input_tests/reader_coverage.csv";
    loadCsv(&simulation, file, info);
    ASSERT_EQ(simulation.get("totalbuscount"), 2.0);
    auto* supply = simulation.getBus(0);
    auto* demand = simulation.getBus(1);
    ASSERT_NE(supply, nullptr);
    ASSERT_NE(demand, nullptr);
    EXPECT_EQ(supply->getName(), "supply");
    EXPECT_EQ(demand->getName(), "demand");
    EXPECT_EQ(supply->getType(), GridBus::BusType::SLK);
    EXPECT_NEAR(supply->get("basevoltage", units::kV), 115.0, 1e-12);
    EXPECT_NEAR(demand->getVoltage(), 0.98, 1e-12);
    auto* feeder = simulation.getLink(0);
    ASSERT_NE(feeder, nullptr);
    EXPECT_EQ(feeder->getBus(1), supply);
    EXPECT_EQ(feeder->getBus(2), demand);
    EXPECT_DOUBLE_EQ(feeder->get("r"), 0.01);
    auto* monitor = simulation.getRelay(0);
    ASSERT_NE(monitor, nullptr);
    EXPECT_EQ(monitor->find("source"), supply);
    EXPECT_EQ(monitor->find("sink"), demand);
}

TEST(ReaderInfoTests, ElementDefinitionsDirectoriesAndTranslations)
{
    auto xml = std::make_shared<XmlReaderElement>();
    ASSERT_TRUE(xml->parse(R"(<simulation>
        <define name="integer" value="2+3" eval="true"/>
        <define string="fraction" replacement="3/2" eval="true"/>
        <define name="fixed" locked="1">initial</define>
        <define name="recursive" value="recursive"/>
        <define value="missing_name"/>
        <directory value=")" +
                           std::string(xmlTestDirectory) + R"("/>
        <directory>.</directory>
        <translate name="machine" component="generator"/>
        <translate string="wire" component="link" type="ac"/>
        <translate component="load" type="zip"/>
        <translate name="bus" type="ac"/>
        <translate name="repeat" component="repeat"/>
        <translate/>
        <custom name="custom_load" args="2"><load/></custom>
        <custom/>
    </simulation>)"));
    std::shared_ptr<ReaderElement> root = xml;
    ReaderInfo info;
    loadDefines(root, info);
    EXPECT_EQ(info.checkDefines("integer"), "5");
    EXPECT_DOUBLE_EQ(std::stod(info.checkDefines("fraction")), 1.5);
    info.addDefinition("fixed", "overwritten");
    EXPECT_EQ(info.checkDefines("fixed"), "initial");
    EXPECT_EQ(info.checkDefines("recursive"), "recursive");
    loadDirectories(root, info);
    std::string file = "test_xmltest1.xml";
    EXPECT_TRUE(info.checkFileParam(file));
    EXPECT_NE(file.find("xml_tests"), std::string::npos);
    loadTranslations(root, info);
    EXPECT_EQ(info.objectNameTranslate("machine"), "generator");
    EXPECT_EQ(info.objectNameTranslate("wire"), "link");
    EXPECT_EQ(info.objectNameTranslate("repeat"), "repeat");
    loadCustomSections(root, info);
    ASSERT_TRUE(info.isCustomElement("custom_load"));
    const auto [element, arguments] = info.getCustomElement("custom_load");
    EXPECT_EQ(arguments, 2);
    EXPECT_TRUE(element->hasElement("load"));
    EXPECT_EQ(root->getName(), "simulation");
}

TEST(ReaderInfoTests, HelperAttributesAndElementsApplyDefinitionsAndIgnoreUnknownFields)
{
    auto xml = std::make_shared<XmlReaderElement>();
    ASSERT_TRUE(xml->parse(R"(<event name="event_name" time="start_time" value="5"
        ignore="unused" unknown="ignored"><value>final_value</value>
        <time>2+3</time><armed>0</armed><unknown>3</unknown><ignore>ignored</ignore>
        </event>)"));
    std::shared_ptr<ReaderElement> root = xml;
    ReaderInfo info;
    info.addDefinition("start_time", "2");
    info.addDefinition("final_value", "7.5");
    Event event;
    ZipLoad target;
    event.setTarget(&target, "p");
    setAttributes(&event, root, "event", info, {"ignore"});
    EXPECT_EQ(event.getName(), "event_name");
    EXPECT_EQ(event.nextTriggerTime(), CoreTime(2.0));
    setParams(&event, root, "event", info, {"ignore"});
    EXPECT_EQ(event.nextTriggerTime(), CoreTime(5.0));
    EXPECT_FALSE(event.isArmed());
    EXPECT_EQ(event.trigger(), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.get("p"), 7.5);
}

TEST(ReaderInfoTests, Defines)
{
    ReaderInfo readerInfo;
    readerInfo.addDefinition("bob", "rt");
    readerInfo.addDefinition("bb2", "rt2");
    readerInfo.addDefinition("bbnum", "3");
    auto text1 = readerInfo.checkDefines("bob");
    EXPECT_EQ(text1, "rt");
    auto text2 = readerInfo.checkDefines("bb2");
    EXPECT_EQ(text2, "rt2");
    // test the substring replacement
    auto text3 = readerInfo.checkDefines("$bob$_and_$bb2$");
    EXPECT_EQ(text3, "rt_and_rt2");
    // test numerical conversion with string replacement
    auto text4 = readerInfo.checkDefines("object$bbnum*2$");
    EXPECT_EQ(text4, "object6");
    // test numerical conversion with string replacement for floating point
    auto text5 = readerInfo.checkDefines("object$bbnum*3.3$");
    EXPECT_EQ(text5, "object9.9");
    // test secondary conversion after numeric conversion
    readerInfo.addDefinition("object99", "fred");
    auto text6 = readerInfo.checkDefines("object$bbnum*33$");
    EXPECT_EQ(text6, "fred");
    // test embedded $'s
    auto text7 = readerInfo.checkDefines("$object$bbnum*33$$$bbnum*2$");
    EXPECT_EQ(text7, "fred6");
}

TEST(ReaderInfoTests, IteratedDefine)
{
    ReaderInfo readerInfo;
    readerInfo.addDefinition("bob", "rt");
    readerInfo.addDefinition("rt", "rtb");
    auto text1 = readerInfo.checkDefines("bob");
    EXPECT_EQ(text1, "rtb");

    readerInfo.addDefinition("rtbrtb", "rtb^2");
    auto text2 = readerInfo.checkDefines("$rt$$rt$");
    EXPECT_EQ(text2, "rtb^2");
}

TEST(ReaderInfoTests, DefinitionScope)
{
    ReaderInfo readerInfo;
    readerInfo.addDefinition("bob", "rt");
    readerInfo.addDefinition("bb2", "rt2");
    auto scopeId = readerInfo.newScope();
    readerInfo.addDefinition("bob2", "rt3");
    auto text1 = readerInfo.checkDefines("bob2");
    EXPECT_EQ(text1, "rt3");
    readerInfo.closeScope(scopeId);
    text1 = readerInfo.checkDefines("bob2");
    EXPECT_EQ(text1, "bob2");
    // check overwritten definitions in different scopes
    readerInfo.addDefinition("scope", "scope0");
    readerInfo.newScope();
    readerInfo.addDefinition("scope", "scope1");
    readerInfo.newScope();
    readerInfo.addDefinition("scope", "scope2");
    text1 = readerInfo.checkDefines("scope");
    EXPECT_EQ(text1, "scope2");
    readerInfo.closeScope();
    text1 = readerInfo.checkDefines("scope");
    EXPECT_EQ(text1, "scope1");
    readerInfo.closeScope();
    text1 = readerInfo.checkDefines("scope");
    EXPECT_EQ(text1, "scope0");
    readerInfo.closeScope();
    text1 = readerInfo.checkDefines("scope");
    EXPECT_EQ(text1, "scope0");
}

TEST(ReaderInfoTests, Directories)
{
    ReaderInfo readerInfo;
    readerInfo.addDirectory(std::string{xmlTestDirectory});

    std::string test1 = "test_xmltest1.xml";

    auto res = readerInfo.checkFileParam(test1, false);

    EXPECT_TRUE(res);
    EXPECT_EQ(test1, makeXmlTestPath("test_xmltest1.xml"));

    ReaderInfo scopedReaderInfo;
    scopedReaderInfo.addDirectory(GRIDDYN_TEST_DIRECTORY);
    std::string testfile = "location_testFile.txt";

    res = scopedReaderInfo.checkFileParam(testfile, false);
    EXPECT_TRUE(res);
    EXPECT_TRUE((testfile == (std::string(GRIDDYN_TEST_DIRECTORY) + "\\location_testFile.txt")) ||
                (testfile == (std::string(GRIDDYN_TEST_DIRECTORY) + "/location_testFile.txt")));
    scopedReaderInfo.newScope();
    scopedReaderInfo.addDirectory(std::string{xmlTestDirectory});
    // this file is in 2 locations to ensure the recent directory takes precedence
    testfile = "location_testFile.txt";

    res = scopedReaderInfo.checkFileParam(testfile, false);
    EXPECT_TRUE(res);
    EXPECT_EQ(testfile, makeXmlTestPath("location_testFile.txt"));
    scopedReaderInfo.closeScope();
    testfile = "location_testFile.txt";

    res = scopedReaderInfo.checkFileParam(testfile, false);
    EXPECT_TRUE(res);
    EXPECT_TRUE((testfile == (std::string(GRIDDYN_TEST_DIRECTORY) + "\\location_testFile.txt")) ||
                (testfile == (std::string(GRIDDYN_TEST_DIRECTORY) + "/location_testFile.txt")));
    // now check if we close the extra scope;
    scopedReaderInfo.closeScope();
    testfile = "location_testFile.txt";

    res = scopedReaderInfo.checkFileParam(testfile, false);
    EXPECT_TRUE(res);
    EXPECT_TRUE((testfile == (std::string(GRIDDYN_TEST_DIRECTORY) + "\\location_testFile.txt")) ||
                (testfile == (std::string(GRIDDYN_TEST_DIRECTORY) + "/location_testFile.txt")));
}
