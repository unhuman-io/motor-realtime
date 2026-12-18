#pragma once
#include "CLI11.hpp"
#include <algorithm>
#include <functional>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

// Tab completion answered from the options that the command line is parsed with:
//   motor_util --complete WORD(S)             what fits as the last word of that line
//   motor_util --complete-value WHAT [WORD]   only the values of one option (-e), or one of
//                                             the lists (eth-interfaces), for other
//                                             programs that take the same values
// It prints a line for each offer. A line that starts with @ is for the shell to fill in,
// see motor_util_completion.bash.
struct Completion {
    struct Line {
        // the options before the typed word, each with its values
        std::vector<std::pair<const CLI::Option*, std::vector<std::string>>> given;

        std::string value(const CLI::Option* option, const std::string& otherwise) const {
            for (auto it = given.rbegin(); it != given.rend(); ++it) {
                if (it->first == option && !it->second.empty()) {
                    return it->second.back();
                }
            }
            return otherwise;
        }
        bool has(const CLI::Option* option) const {
            return std::any_of(given.begin(), given.end(), [&](const auto& g) { return g.first == option; });
        }
    };

    // lists by name, for --complete-value
    std::map<std::string, std::function<std::vector<std::string>()>> lists;
    // what tab offers as a value of an option
    std::map<const CLI::Option*, std::function<std::vector<std::string>(const Line&)>> values;

    // an option that takes one of the names of a map, which are then also what tab offers
    template <class T>
    CLI::Option* choices(CLI::Option* option, const std::vector<std::pair<std::string, T>>& map) {
        option->transform(CLI::CheckedTransformer(map, CLI::ignore_case));
        values[option] = [&map](const Line&) {
            std::vector<std::string> names;
            for (const auto& pair : map) {
                names.push_back(pair.first);
            }
            return names;
        };
        return option;
    }
    // the map is kept by reference
    template <class T>
    CLI::Option* choices(CLI::Option*, std::vector<std::pair<std::string, T>>&&) = delete;

    int run(CLI::App& app, bool value_of_option, std::vector<std::string> words) const {
        std::vector<std::string> offers;
        std::string typed;
        if (value_of_option) {
            if (words.empty()) {
                return 1;
            }
            typed = words.size() > 1 ? words[1] : "";
            const auto list = lists.find(words[0]);
            const auto value = values.find(app.get_option_no_throw(words[0]));
            if (list != lists.end()) {
                offers = list->second();
            } else if (value != values.end()) {
                offers = value->second(Line());
            }
        } else {
            if (!words.empty()) {
                typed = words.back();
                words.pop_back();
            }
            offers = line_offers(app, words);
        }
        std::set<std::string> printed;
        for (const std::string& offer : offers) {
            if (!offer.empty() && (offer[0] == '@' || offer.compare(0, typed.size(), typed) == 0) && printed.insert(offer).second) {
                std::cout << offer << '\n';
            }
        }
        return 0;
    }

 private:
    std::vector<std::string> line_offers(CLI::App& app, const std::vector<std::string>& words) const {
        CLI::App* at = &app;
        std::set<const CLI::App*> used;
        Line line;
        const CLI::Option* option = nullptr;
        int taken = 0;
        const auto find_option = [&](const std::string& word) -> const CLI::Option* {
            const std::string name = word.substr(0, word.find('='));
            for (const CLI::App* a = at; a != nullptr; a = a->get_fallthrough() ? a->get_parent() : nullptr) {
                for (const CLI::Option* o : a->get_options()) {
                    if (o->check_name(name)) {
                        return o;
                    }
                }
            }
            return nullptr;
        };
        // as CLI11: a subcommand of this one or of one above, that is not on the line yet
        const auto find_subcommand = [&](const std::string& word) -> CLI::App* {
            for (CLI::App* a = at; a != nullptr; a = a->get_parent()) {
                for (CLI::App* sub : a->get_subcommands({})) {
                    if (sub->check_name(word) && used.count(sub) == 0) {
                        return sub;
                    }
                }
            }
            return nullptr;
        };
        const auto wants_value = [&] { return option != nullptr && taken < option->get_items_expected_max(); };
        for (const std::string& word : words) {
            const CLI::Option* named = word.size() > 1 && word[0] == '-' ? find_option(word) : nullptr;
            if (named != nullptr) {
                option = named;
                taken = 0;
                line.given.push_back({option, {}});
                const size_t equals = word.find('=');
                if (equals != std::string::npos) {
                    line.given.back().second.push_back(word.substr(equals + 1));
                    taken = 1;
                }
            } else if (wants_value() && (taken < option->get_items_expected_min() || find_subcommand(word) == nullptr)) {
                taken++;
                line.given.back().second.push_back(word);
            } else {
                option = nullptr;
                if (CLI::App* sub = find_subcommand(word)) {
                    used.insert(sub);
                    at = sub;
                }
            }
        }
        std::vector<std::string> offers;
        if (wants_value()) {
            const auto value = values.find(option);
            if (value != values.end()) {
                offers = value->second(line);
            }
            if (taken < option->get_items_expected_min()) {
                return offers;
            }
        }
        // get_options has those of the subcommands above too, where they are taken there
        for (const CLI::Option* o : at->get_options()) {
            for (const std::string& name : o->get_lnames()) {
                offers.push_back("--" + name);
            }
            for (const std::string& name : o->get_snames()) {
                offers.push_back("-" + name);
            }
        }
        for (const CLI::App* a = at; a != nullptr; a = a->get_parent()) {
            for (const CLI::App* sub : a->get_subcommands({})) {
                if (used.count(sub) == 0) {
                    offers.push_back(sub->get_name());
                }
            }
        }
        return offers;
    }
};
