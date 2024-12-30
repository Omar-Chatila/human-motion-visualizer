#include "LCDFM.h"
#include <cstdlib>
#include <iostream>

LCDFM::LCDFM(float *p_G, const int p_n, const int p_m) : G(p_G), n(p_n), m(p_m) {
    Nodes = static_cast<Node **>(malloc(n * m * sizeof(Node *)));
}

LCDFM::~LCDFM() {
    for (int i = 0; i < n * m; ++i) {
        delete Nodes[i];
    }
    free(Nodes);
    free(G);
}

std::pair<std::vector<int>, float> LCDFM::ComputeDiscreteLCFM() {
    Nodes[I(0, 0)] = new Node(G[I(0, 0)]);
    Node *current = Nodes[I(0, 0)];
    for (int i = 1; i < n; ++i) {
        current->below = new Node(G[I(i, 0)]);;
        current->below->parent = current;
        current = current->below;
        Nodes[I(i, 0)] = current;
    }
    current = Nodes[I(0, 0)];
    for (int j = 1; j < m; ++j) {
        current->right = new Node(G[I(0, j)]);;
        current->right->parent = current;
        current = current->right;
        Nodes[I(0, j)] = current;
    }

    for (int i = 1; i < n; ++i) {
        for (int j = 1; j < m; ++j) {
            auto *to_add = new Node(G[I(i, j)]);
            AddToTree(i, j, to_add);
        }
    }
    // Extract path and cost
    auto *lastElement = Nodes[n * m - 1];
    std::vector<int> path;
    float cost = 0.0f;
    int cI = n * m - 1;
    path.emplace_back(cI);
    while (lastElement != Nodes[I(0, 0)]) {
        cost += lastElement->value;
        const auto *temp = lastElement;
        lastElement = lastElement->parent;
        if (lastElement->below == temp) {
            cI = cI - m;
        } else if (lastElement->diag == temp) {
            cI = cI - m - 1;
        } else {
            cI = cI - 1;
        }
        path.emplace_back(cI);
    }
    std::reverse(path.begin(), path.end());
    cost += Nodes[0]->value;
    return {path, cost};
}

void LCDFM::AddToTree(const int i, const int j, Node *toAdd) const {
    Node *c1 = Nodes[I(i - 1, j)];
    Node *c2 = Nodes[I(i - 1, j - 1)];
    Node *c3 = Nodes[I(i, j - 1)];

    Node *lca_c1c2 = Node::LCA(c1, c2);
    Node *lca_c1c3 = Node::LCA(c1, c3);
    Node *lca_c2c3 = Node::LCA(c2, c3);

    auto [cost1_2, cost2_1] = Node::getPathCost(c1, c2, lca_c1c2);
    auto [cost1_3, cost3_1] = Node::getPathCost(c1, c3, lca_c1c3);
    auto [cost2_3, cost3_2] = Node::getPathCost(c2, c3, lca_c2c3);

    const float max_c1 = std::max(cost1_2, cost1_3);
    const float max_c2 = std::max(cost2_1, cost2_3);
    const float max_c3 = std::max(cost3_1, cost3_2);

    if (max_c1 <= max_c2 && max_c1 <= max_c3) {
        toAdd->parent = c1;
        c1->below = toAdd;
    } else if (max_c2 <= max_c3) {
        toAdd->parent = c2;
        c2->diag = toAdd;
    } else {
        toAdd->parent = c3;
        c3->right = toAdd;
    }
    Nodes[I(i, j)] = toAdd;
}
