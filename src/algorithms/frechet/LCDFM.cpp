#include "LCDFM.h"
#include <cstdlib>
#include <iostream>

LCDFM::LCDFM(float *p_G, const int p_n, const int p_m) : G(p_G), n(p_n), m(p_m) {
    Nodes = static_cast<Node **>(malloc(n * m * sizeof(Node *)));
}

LCDFM::~LCDFM() {
    Node *root = Nodes[0];
    delete root->diag;
    delete root->below;
    delete root->right;
    delete root;
    free(Nodes);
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
            auto *n = new Node(G[I(i, j)]);
            AddToTree(i, j, n);
        }
    }
    auto *lastElement = Nodes[I(n - 1, m - 1)];
    std::vector<int> path;
    float cost = 0.0f;
    int cI = I(n - 1, m - 1);
    while (lastElement != Nodes[I(0, 0)]) {
        cost += lastElement->value;
        const auto *temp = lastElement;
        lastElement = lastElement->parent;
        if (lastElement->below == temp) {
            cI = cI - m;
        } else if (lastElement->diag == temp) {
            cI = cI - m - 1;
        } else {
            cI = cI - m + 1;
        }
        path.emplace_back(cI);
    }
    return {path, cost};
}

void LCDFM::AddToTree(const int i, const int j, Node *toAdd) const {
    const auto c1 = Nodes[I(i - 1, j)];
    const auto c2 = Nodes[I(i - 1, j - 1)];
    const auto c3 = Nodes[I(i, j - 1)];

    const auto lca_c1c2 = Node::LCA(c1, c2);
    const auto lca_c1c3 = Node::LCA(c1, c3);
    const auto lca_c2c3 = Node::LCA(c2, c3);

    const auto d1d2 = Node::getPathCost(c1, c2, lca_c1c2);
    const auto d1d3 = Node::getPathCost(c1, c3, lca_c1c3);
    const auto d2d3 = Node::getPathCost(c2, c3, lca_c2c3);

    const float max_c1 = std::max(d1d2.first, d1d3.first);
    const float max_c2 = std::max(d1d2.second, d2d3.first);
    const float max_c3 = std::max(d1d3.second, d2d3.second);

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
