// Copyright 2026 Andrei Dimitrief-Jianu
// SPDX-License-Identifier: Apache-2.0

#include "agentic/transport/TokenStore.h"

#include "agentic/testing/Expect.h"

#include <string>

TEST(TokenStore, TokenStoreAddsTokensWithDistinctValuesAndIncreasingIds) {
  mcp::TokenStore store;
  const auto a = store.add("laptop");
  const auto b = store.add("");
  REQUIRE(a.value.size() == 32);
  REQUIRE(a.value.find_first_not_of("0123456789abcdef") == std::string::npos);
  REQUIRE(a.value != b.value);
  REQUIRE(b.id > a.id);
  REQUIRE_FALSE(a.lastUsed.has_value());

  const auto list = store.list();
  REQUIRE(list.size() == 2);
  REQUIRE(list[0].id == a.id);
  REQUIRE(list[0].label == "laptop");
  REQUIRE(list[1].id == b.id);
  REQUIRE(list[1].label.empty());
}

TEST(TokenStore, TokenStoreAuthenticatesOnlyListedValuesAndStampsLastUse) {
  mcp::TokenStore store;
  const auto a = store.add("a");
  REQUIRE_FALSE(store.authenticate(""));
  REQUIRE_FALSE(store.authenticate("unknown"));
  REQUIRE_FALSE(store.authenticate(a.value.substr(1)));
  REQUIRE_FALSE(store.authenticate(a.value + "0"));
  REQUIRE_FALSE(store.list()[0].lastUsed.has_value());

  REQUIRE(store.authenticate(a.value));
  REQUIRE(store.list()[0].lastUsed.has_value());
}

TEST(TokenStore, TokenStoreRemoveRevokesATokenAnEmptyStoreAcceptsNothing) {
  mcp::TokenStore store;
  const auto a = store.add("a");
  const auto b = store.add("b");
  REQUIRE(store.remove(a.id));
  REQUIRE_FALSE(store.remove(a.id));
  REQUIRE_FALSE(store.authenticate(a.value));
  REQUIRE(store.authenticate(b.value));

  REQUIRE(store.remove(b.id));
  REQUIRE(store.list().empty());
  REQUIRE_FALSE(store.authenticate(b.value));
  REQUIRE_FALSE(store.authenticate(""));
}

TEST(TokenStore, TokenStoreAddValueKeepsAGivenValueAndDoesNotDuplicateIt) {
  mcp::TokenStore store;
  const auto first = store.addValue("fixed-token", "startup");
  const auto again = store.addValue("fixed-token", "other");
  REQUIRE(again.id == first.id);
  REQUIRE(store.list().size() == 1);
  REQUIRE(store.list()[0].label == "startup");
  REQUIRE(store.authenticate("fixed-token"));

  // Ids are never reused after a removal.
  REQUIRE(store.remove(first.id));
  REQUIRE(store.add("").id > first.id);
}
