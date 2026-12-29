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
#include "fileInput/readerHelper.h"
#include "formatInterpreters/XmlReaderElement.h"
#include "formatInterpreters/iniReaderElement.h"
#include "formatInterpreters/jsonReaderElement.h"
#include "formatInterpreters/yamlReaderElement.h"
#include "griddyn/GridBus.h"
#include "griddyn/Link.h"
#include "griddyn/Relay.h"
#include "griddyn/events/Event.h"
#include "griddyn/gridDynDefinitions.hpp"
#include "griddyn/loads/ZipLoad.h"
#include "utilities/GridRandom.h"
#include "utilities/zipUtilities.h"
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>

static constexpr std::string_view xmlTestDirectory{GRIDDYN_TEST_DIRECTORY "/xml_tests/"};

static std::string makeXmlTestPath(std::string_view fileName)
{
    return std::string{xmlTestDirectory} + std::string{fileName};
}
using namespace griddyn;

TEST(ReaderInfoTests, ConfigurationSeedUsesUnsignedAttributesAndChildValues)
{
    struct RestoreSeed {
        unsigned int seed = utilities::GridRandom::getSeed();
        ~RestoreSeed() { utilities::GridRandom::setSeed(seed); }
    } restore;
    auto xml = std::make_shared<XmlReaderElement>();
    std::shared_ptr<ReaderElement> root = xml;
    ReaderInfo info;
    ASSERT_TRUE(xml->parse(R"(<simulation><configuration seed=" +123 "/></simulation>)"));
    readConfigurationFields(root, info);
    EXPECT_EQ(utilities::GridRandom::getSeed(), 123U);
    ASSERT_TRUE(
        xml->parse(R"(<simulation><configuration><seed>456</seed></configuration></simulation>)"));
    readConfigurationFields(root, info);
    EXPECT_EQ(utilities::GridRandom::getSeed(), 456U);
    ASSERT_TRUE(
        xml->parse(R"(<simulation><configuration seed="999999999999999999999"/></simulation>)"));
    EXPECT_NO_THROW(readConfigurationFields(root, info));
    EXPECT_EQ(utilities::GridRandom::getSeed(), 456U);
}

TEST(ReaderInfoTests, IniNumericAttributesPreserveDefaultsAndUnits)
{
    IniReaderElement reader;
    EXPECT_EQ(reader.getAttributeValue("number"), readerNullVal);
    EXPECT_FALSE(reader.hasElement("param"));
    ASSERT_TRUE(
        reader.loadFile(GRIDDYN_TEST_DIRECTORY "/element_reader_tests/ini_numeric_fields.ini"));
    EXPECT_DOUBLE_EQ(reader.getAttributeValue("NUMBER"), 0.25);
    EXPECT_DOUBLE_EQ(reader.getAttributeValue("hex"), 6.0);
    EXPECT_EQ(reader.getAttributeValue("overflow"), readerNullVal);
    EXPECT_EQ(reader.getAttributeValue("empty"), readerNullVal);
    EXPECT_EQ(reader.getAttributeValue("missing"), readerNullVal);

    auto section = reader.firstChild("param");
    ASSERT_TRUE(section->isValid());
    EXPECT_EQ(section->getValue(), readerNullVal);
    EXPECT_EQ(section->getAttributeValue("value"), readerNullVal);
    EXPECT_DOUBLE_EQ(section->getAttribute("value").getValue(), 13.8);
    const auto voltage = getElementParam(section);
    ASSERT_TRUE(voltage.valid);
    EXPECT_FALSE(voltage.stringType);
    EXPECT_DOUBLE_EQ(voltage.value, 13.8);
    EXPECT_EQ(voltage.paramUnits, units::kV);
}

TEST(ReaderInfoTests, NativeNumericGettersPreserveUnitsAndStringFallbacks)
{
    struct Case {
        const char* format;
        std::shared_ptr<ReaderElement> reader;
        const char* document;
    };
    const std::array cases{
        Case{"XML", std::make_shared<XmlReaderElement>(), R"(
            <model number=" +1.25 " suffix="13.8kV" tooLarge="9e999">
                <text> +2.5e-1 </text>
                <overflow>9e999</overflow>
                <param name="basevoltage" value="13.8kV"/>
            </model>)"},
        Case{"YAML", std::make_shared<YamlReaderElement>(), R"(
            number: ' +1.25 '
            suffix: 13.8kV
            tooLarge: '9e999'
            text: [' +2.5e-1 ']
            overflow: ['9e999']
            param: {name: basevoltage, value: 13.8kV})"},
        Case{"JSON", std::make_shared<JsonReaderElement>(), R"({
            "number": " +1.25 ", "suffix": "13.8kV", "tooLarge": "9e999",
            "text": [" +2.5e-1 "], "overflow": ["9e999"],
            "param": {"name": "basevoltage", "value": "13.8kV"}
        })"},
    };
    for (const auto& [format, reader, document] : cases) {
        SCOPED_TRACE(format);
        ASSERT_TRUE(reader->parse(document));
        EXPECT_DOUBLE_EQ(reader->getAttributeValue("number"), 1.25);
        EXPECT_EQ(reader->getAttributeValue("suffix"), readerNullVal);
        EXPECT_EQ(reader->getAttributeValue("tooLarge"), readerNullVal);
        EXPECT_EQ(reader->getAttributeValue("missing"), readerNullVal);
        EXPECT_DOUBLE_EQ(reader->getAttribute("suffix").getValue(), 13.8);
        EXPECT_DOUBLE_EQ(reader->firstChild("text")->getValue(), 0.25);

        const auto voltage = getElementParam(reader->firstChild("param"));
        ASSERT_TRUE(voltage.valid);
        EXPECT_FALSE(voltage.stringType);
        EXPECT_DOUBLE_EQ(voltage.value, 13.8);
        EXPECT_EQ(voltage.paramUnits, units::kV);

        const auto overflow = reader->firstChild("overflow");
        EXPECT_EQ(overflow->getValue(), readerNullVal);
        auto parameter = getElementParam(overflow);
        ReaderInfo info;
        processParamString(parameter, info);
        EXPECT_TRUE(parameter.stringType);
        EXPECT_EQ(parameter.strVal, "9e999");
    }
}

TEST(ReaderInfoTests, GdzUsesNumericParsingFromPackagedReaders)
{
    const auto identifier = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto archiveName = "gdz_numeric_" + std::to_string(identifier);
    const auto extraction = std::filesystem::temp_directory_path() / archiveName;
    ASSERT_TRUE(std::filesystem::create_directory(extraction));
    struct Cleanup {
        const std::filesystem::path& directory;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove_all(directory, error);
        }
    } cleanup{extraction};

    // The GDZ loader extracts to the temp directory using the archive stem.
    const auto archive = extraction / (archiveName + ".gdz");
    const auto contents = extraction / "contents";
    const auto resources = contents / "resources";
    ASSERT_TRUE(std::filesystem::create_directories(resources));
    std::ofstream(contents / "simulation.xml") << R"(<simulation>
        <basepower> +1.25e2 </basepower>
        <import file="gdz_numeric_buses.csv"/>
        <bus name="archive_source" type="slk">
            <basevoltage>13.8kV</basevoltage>
            <voltage> +1.03 </voltage>
        </bus>
    </simulation>)";
    std::ofstream(resources / "gdz_numeric_buses.csv")
        << "bus,name,type,basevoltage(kv),voltage(PU)\n"
           "+003,archive_demand,pq,115kV,\n";
    ASSERT_EQ(utilities::zipFolder(archive.string(), contents.string()), 0);

    auto simulation = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(simulation, archive.string()));
    EXPECT_DOUBLE_EQ(simulation->get("basepower", units::MW), 125.0);
    ASSERT_EQ(simulation->getInt("totalbuscount"), 2);
    const auto* source = dynamic_cast<GridBus*>(simulation->find("archive_source"));
    const auto* demand = dynamic_cast<GridBus*>(simulation->findByUserID("bus", 3));
    ASSERT_NE(source, nullptr);
    ASSERT_NE(demand, nullptr);
    EXPECT_DOUBLE_EQ(source->get("basevoltage", units::kV), 13.8);
    EXPECT_DOUBLE_EQ(source->getVoltage(), 1.03);
    EXPECT_EQ(demand->getName(), "archive_demand");
    EXPECT_DOUBLE_EQ(demand->get("basevoltage", units::kV), 115.0);
    EXPECT_DOUBLE_EQ(demand->getVoltage(), 1.0);
}

TEST(ReaderInfoTests, ArrayUsesRangeWhenCountIsOutsideIntegerBounds)
{
    auto xml = std::make_shared<XmlReaderElement>();
    ASSERT_TRUE(xml->parse(R"(<simulation>
        <define name="lastBus" value="3"/>
        <array count="1e20">
            <define name="lastBus" value="10"/>
            <bus name="unused"/>
        </array>
        <array count="1e20" start="+2" stop="lastBus+1" interval="1.9">
            <bus name="bus_$#index$"/>
        </array>
    </simulation>)"));
    std::shared_ptr<ReaderElement> root = xml;
    GridDynSimulation simulation;
    ReaderInfo info;
    readSimulationElement(root, info, nullptr, &simulation);
    EXPECT_EQ(simulation.getInt("totalbuscount"), 3);
    EXPECT_EQ(simulation.find("unused"), nullptr);
    EXPECT_NE(simulation.find("bus_2"), nullptr);
    EXPECT_NE(simulation.find("bus_4"), nullptr);
}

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

TEST(ReaderInfoTests, CsvDistinguishesCompleteIdentifiersFromNamesAndLegacyValues)
{
    GridDynSimulation simulation;
    ReaderInfo info;
    const std::string file = GRIDDYN_TEST_DIRECTORY "/input_tests/csv_numeric_identifiers.csv";
    ASSERT_NO_THROW(loadCsv(&simulation, file, info));
    ASSERT_EQ(simulation.getInt("totalbuscount"), 3);
    auto* source = dynamic_cast<GridBus*>(simulation.findByUserID("bus", 1));
    auto* yard = dynamic_cast<GridBus*>(simulation.find("1yard"));
    auto* demand = dynamic_cast<GridBus*>(simulation.findByUserID("bus", 3));
    ASSERT_NE(source, nullptr);
    ASSERT_NE(yard, nullptr);
    ASSERT_NE(demand, nullptr);
    EXPECT_EQ(source->getName(), "supply");
    EXPECT_EQ(demand->getName(), "demand");
    EXPECT_DOUBLE_EQ(source->get("basevoltage", units::kV), 115.0);
    EXPECT_DOUBLE_EQ(yard->getVoltage(), 0.98);
    EXPECT_DOUBLE_EQ(demand->getVoltage(), 1.0);

    const auto* feeder = dynamic_cast<Link*>(simulation.find("feeder"));
    ASSERT_NE(feeder, nullptr);
    EXPECT_EQ(feeder->getBus(1), source);
    EXPECT_EQ(feeder->getBus(2), yard);
    EXPECT_DOUBLE_EQ(feeder->get("r"), 0.012);
    const auto* decimal = dynamic_cast<Link*>(simulation.find("decimal"));
    ASSERT_NE(decimal, nullptr);
    EXPECT_EQ(decimal->getBus(1), source);
    EXPECT_EQ(decimal->getBus(2), demand);
    EXPECT_DOUBLE_EQ(decimal->get("r"), 0.0);
    for (const auto* name : {"fraction", "overflow", "wrong_type"}) {
        SCOPED_TRACE(name);
        const auto* link = dynamic_cast<Link*>(simulation.find(name));
        ASSERT_NE(link, nullptr);
        EXPECT_EQ(link->getBus(2), nullptr);
    }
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
