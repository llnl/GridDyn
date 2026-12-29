/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fileInput.h"
#include "gmlc/utilities/stringOps.h"
#include "gmlc/utilities/string_viewConversion.h"
#include "readerHelper.h"
#include "utilities/NumericParser.hpp"
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
using gmlc::utilities::numeric_conversion;

void loadMatlabFile(CoreObject* parentObject,
                    const std::string& fileName,
                    const BasicReaderInfo& readerOptions)
{
    auto infile = openInputFile(fileName);
    std::stringstream stringStream;
    stringStream << infile.rdbuf();
    std::string fileText = stringStream.str();
    infile.close();
    if (fileText.empty()) {
        std::cout << "Warning file " << fileName << "is invalid or empty\n";
        return;
    }
    removeMatlabComments(fileText);
    size_t functionPos = fileText.find("function");

    const size_t matPowerPos = fileText.find("mpc");
    if ((functionPos != std::string::npos) || (matPowerPos != std::string::npos)) {
        if (functionPos == std::string::npos) {
            functionPos = 0;
        }
        size_t equalsPos = fileText.find_first_of('=', functionPos + 9);
        const std::string baseName = gmlc::utilities::stringOps::trim(
            fileText.substr(functionPos + 9, equalsPos - functionPos - 9));

        size_t busPos = fileText.find(baseName + ".bus");
        if (busPos != std::string::npos) {
            loadMatPower(parentObject, fileText, baseName, readerOptions);
        } else {
            equalsPos = fileText.find("MatDyn");
            if (equalsPos != std::string::npos) {
                equalsPos = fileText.find("event");
                if (equalsPos != std::string::npos) {
                    loadMatDynEvent(parentObject, fileText, readerOptions);
                } else {
                    loadMatDyn(parentObject, fileText, readerOptions);
                }
            } else {
                equalsPos = fileText.find("exc");
                if (equalsPos != std::string::npos) {
                    busPos = fileText.find("gov");
                    if (busPos != std::string::npos) {
                        loadMatDyn(parentObject, fileText, readerOptions);
                    } else {
                        std::cout << "unrecognized file structure\n";
                    }
                } else {
                    equalsPos = fileText.find("event");
                    if (equalsPos != std::string::npos) {
                        loadMatDynEvent(parentObject, fileText, readerOptions);
                    } else {
                        std::cout << "unrecognized file structure\n";
                    }
                }
            }
        }
    } else {
        const size_t busConfigPos =
            fileText.find("Bus.con");  // look for the Psat bus configuration array
        if (busConfigPos != std::string::npos) {
            loadPSAT(parentObject, fileText, readerOptions);
        }
    }
}

void removeMatlabComments(std::string& text)
{
    size_t commentPos = text.find_first_of('%');
    while (commentPos != std::string::npos) {
        const size_t lineEndPos = text.find_first_of('\n', commentPos);
        text.erase(commentPos, lineEndPos - commentPos);
        commentPos = text.find_first_of('%', commentPos);
    }
}

bool readMatlabArray(const std::string& name,
                     const std::string& text,
                     mArray& matlabArray,
                     MatlabArrayOptions options)
{
    for (auto position = text.find(name); position != std::string::npos;
         position = text.find(name, position + name.size())) {
        const auto equalsPos = text.find_first_not_of(" \t\r\n", position + name.size());
        if (equalsPos != std::string::npos && text[equalsPos] == '=') {
            readMatlabArray(text, equalsPos + 1, matlabArray, options);
            return true;
        }
    }
    return false;
}

void readMatlabArray(const std::string& text,
                     size_t start,
                     mArray& matlabArray,
                     MatlabArrayOptions options)
{
    using std::string_view;

    const string_view svtext = text;
    const size_t openBracketPos = text.find_first_of('[', start);
    const size_t closeBracketPos = text.find_first_of(']', openBracketPos);
    auto arrayData = svtext.substr(openBracketPos + 1, closeBracketPos - openBracketPos);
    matlabArray.resize(0);

    std::vector<double> rowValues;
    size_t dataStart = 0;
    size_t delimiterPos = arrayData.find_first_of(";]\r\n");
    while (delimiterPos != std::string_view::npos) {
        auto line = arrayData.substr(dataStart, delimiterPos - dataStart);
        gmlc::utilities::string_viewOps::trimString(line);
        // MATLAB permits a newline to end a matrix row.  A newline following
        // an ellipsis is a line continuation, so retain it in the current row
        // and let the token loop discard the ellipsis below.
        if (((arrayData[delimiterPos] == '\r') || (arrayData[delimiterPos] == '\n')) &&
            (line.size() >= 3) && (line.substr(line.size() - 3) == "...")) {
            const bool crlf = arrayData.substr(delimiterPos, 2) == "\r\n";
            delimiterPos = arrayData.find_first_of(";]\r\n", delimiterPos + (crlf ? 2 : 1));
            continue;
        }
        if (line.empty()) {
            dataStart = delimiterPos + 1;
            delimiterPos = arrayData.find_first_of(";]\r\n", dataStart);
            continue;
        }
        auto tokens = gmlc::utilities::stringOps::splitline(
            line, " ,\t\r\n", gmlc::utilities::stringOps::delimiter_compression::on);
        rowValues.resize(tokens.size());
        size_t offset = 0;
        for (size_t tokenIndex = 0; tokenIndex < tokens.size(); ++tokenIndex) {
            if (tokens[tokenIndex] == "...") {
                offset++;
                continue;
            }
            if (tokens[tokenIndex].empty()) {
                offset++;
                continue;
            }
            const auto& token = tokens[tokenIndex];
            const auto column = tokenIndex - offset;
            auto& value = rowValues[column];
            if (column >= options.firstStrictColumn &&
                column - options.firstStrictColumn < options.strictColumnCount) {
                value = parseRealToken(token).valueOr(std::numeric_limits<double>::quiet_NaN());
            } else if (token == "Inf" || token == "inf" || token == "+Inf" || token == "+inf") {
                value = std::numeric_limits<double>::infinity();
            } else if (token == "-Inf" || token == "-inf") {
                value = -std::numeric_limits<double>::infinity();
            } else {
                value = numeric_conversion(token, options.invalidValue);
            }
        }
        rowValues.resize(tokens.size() - offset);
        matlabArray.push_back(rowValues);
        dataStart = delimiterPos + 1;
        delimiterPos = arrayData.find_first_of(";]\r\n", dataStart);
    }
}

stringVec readMatlabCellArray(const std::string& text, size_t start)
{
    stringVec cell;

    const size_t openBracePos = text.find_first_of('{', start);
    const size_t closeBracePos = text.find_first_of('}', openBracePos);
    const std::string arrayData = text.substr(openBracePos + 1, closeBracePos - openBracePos);
    size_t quotePos = arrayData.find_first_of('\'', 0);
    while (quotePos != std::string::npos) {
        const size_t delimiterPos = arrayData.find_first_of(";,}", quotePos + 1);
        if (delimiterPos != std::string::npos) {
            auto line = arrayData.substr(quotePos, delimiterPos - quotePos);
            gmlc::utilities::stringOps::trimString(line);
            if (line[0] == '\'') {
                line = line.substr(1, line.size() - 2);
                gmlc::utilities::stringOps::trimString(line);
            }
            cell.push_back(line);
        }
        quotePos = arrayData.find_first_of('\'', delimiterPos + 1);
    }
    return cell;
}

}  // namespace griddyn
