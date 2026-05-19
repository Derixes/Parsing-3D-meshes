// clang-format off
#include "Mesh.h"

Mesh::Mesh(const char* filename)
{
	int nVerts, nTris, n, k = 0;
	double x, y, z;
	minHeap.push_back(0);

	ifstream file(filename);

	string line;
	getline(file, line);
	getline(file, line);
	stringstream str(line);
	str >> nVerts >> nTris >> n;

	while (k++ < nVerts)
	{
		getline(file, line);
		stringstream str2(line);

		str2 >> x >> y >> z;
		addVertex(x, y, z);
	}
	k = 0;
	while (k++ < nTris)
	{
		getline(file, line);
		stringstream str2(line);

		str2 >> n >> x >> y >> z;
		addTriangle((size_t)x, (size_t)y, (size_t)z);
	}

	file.close();

	buildHeap();
}

size_t Mesh::addVertex(double x, double y, double z) {
    Vertex vertex(verts.size(), x, y, z);
    verts.push_back(vertex);

	return vertex.idx;
}

size_t Mesh::addTriangle(size_t v1, size_t v2, size_t v3) {
    Triangle triangle(tris.size(), v1, v2, v3);
    tris.push_back(triangle);
    
    add_edge(v1, v2);
    add_edge(v2, v3);
    add_edge(v1, v3);
    verts[v1].triList.push_back(triangle.idx);
    verts[v2].triList.push_back(triangle.idx);
    verts[v3].triList.push_back(triangle.idx);
    
    return triangle.idx;
}

void Mesh::add_edge(size_t v1i, size_t v2i) {
    Edge edge(edges.size(), v1i, v2i);
    edge.length = dist(verts[v1i].coords, verts[v2i].coords);
    
    if (!isVertsNeighbour(v1i, v2i)) {
        edges.push_back(edge);
        verts[v1i].edgeList.push_back(edge.idx);
        verts[v1i].vertList.push_back(v2i);
        verts[v2i].edgeList.push_back(edge.idx);
        verts[v2i].vertList.push_back(v1i);
    }
}

void Mesh::buildHeap() {
    minHeap.clear();
    minHeap.push_back(0);
    for (int i = 0; i < edges.size(); ++i) {
        minHeap.push_back(edges[i].idx);
    }
    int last_index = minHeap.size() - 1;
    for (int i = last_index / 2; i > 0; --i) {
        bubble_down(i);
    }
}

void Mesh::bubble_down(int hole) {
    size_t temp = minHeap[hole];
    int child;
    int last_index = minHeap.size() - 1;
    
    for (; hole * 2 <= last_index; hole = child) {
        child = hole * 2;
        if (child != last_index && edges[minHeap[child + 1]].length < edges[minHeap[child]].length)
            ++child;
        if (edges[minHeap[child]].length < edges[temp].length)
            minHeap[hole] = minHeap[child];
        else
            break;
    }
    minHeap[hole] = temp;
}

Edge& Mesh::getEdge(size_t v1, size_t v2) {
    for (size_t i = 0; i < edges.size(); ++i) {
        if (edges[i].v1i == v1 && edges[i].v2i == v2 || edges[i].v1i == v2 && edges[i].v2i == v1)
            return edges[i];
    }
	return edges[0];
}

void Mesh::printVertex(size_t v) {
    if (v < verts.size())
        std::cout << verts[v].coords[0] << ' ' << verts[v].coords[1] << ' ' << verts[v].coords[2] << ' ';
}

void Mesh::printTriangle(size_t t) {
    if (t < tris.size())
        std::cout << 3 << ' ' << tris[t].v1i << ' ' << tris[t].v2i << ' ' << tris[t].v3i << ' ';
}

bool Mesh::isVertsNeighbour(size_t v1, size_t v2) {
    for (size_t i = 0; i < edges.size(); ++i) {
        if (edges[i].v1i == v1 && edges[i].v2i == v2 || edges[i].v1i == v2 && edges[i].v2i == v1)
            return true;
    }
	return false;
}

size_t Mesh::getDegree(size_t v) {

	return verts[v].edgeList.size();
}

int Mesh::getJumpCount(size_t v1, size_t v2)
{
    std::queue<size_t> q;
    std::vector<int> distance(verts.size(), -1);
    std::vector<bool> visited(verts.size(), false);
    size_t curr_vertex;
    size_t adjacent_vertex;
    
    q.push(v1);
    distance[v1] = 0;
    visited[v1] = true;
    
    while (!visited[v2] && !q.empty()) {
        curr_vertex = q.front();
        q.pop();
        
        for (int i = 0; i < verts[curr_vertex].vertList.size(); ++i) {
            adjacent_vertex = verts[curr_vertex].vertList[i];
            if (!visited[adjacent_vertex]) {
                distance[adjacent_vertex] = distance[curr_vertex] + 1;
                q.push(adjacent_vertex);
                visited[adjacent_vertex] = true;
            }
        }
    }
    return distance[v2];
}

double Mesh::getGeodesicDistance(size_t v1, size_t v2) {
    std::vector<double> distance(verts.size(), DBL_MAX);
    std::vector<bool> visited(verts.size(), false);
    size_t curr_vertex_index;
    
    distance[v1] = 0;
    visited[v1] = true;
    curr_vertex_index = v1;

    for (int i = 0; i < verts.size() && visited[v2] == false; ++i) {
        Edge incident_edge;
        size_t adjacent_vertex_index;
        
        // update the distances between current edge and its adjacent edges
        for (int j = 0; j < verts[curr_vertex_index].edgeList.size(); ++j) {
            incident_edge = edges[verts[curr_vertex_index].edgeList[j]];

            // find the adjacent vertex of current vertex
            if (incident_edge.v1i != curr_vertex_index)
                adjacent_vertex_index = incident_edge.v1i;
            else
                adjacent_vertex_index = incident_edge.v2i;
            
            // update distance if smaller path found
            double new_distance = distance[curr_vertex_index] + incident_edge.length;
            if (!visited[adjacent_vertex_index] && new_distance < distance[adjacent_vertex_index]) {
                distance[adjacent_vertex_index] = new_distance;
            }
        }
        // go to the nearest vertex to v1
        size_t min_distance_index = v2;
        for (int j = 1; j < distance.size(); ++j) {
            if (!visited[j] && distance[j] < distance[min_distance_index])
                min_distance_index = j;
        }
        curr_vertex_index = min_distance_index;
        visited[curr_vertex_index] = true;
    }
    return distance[v2];
}

void Mesh::updateVertex(size_t v, double x, double y, double z) {
    size_t incident_edge;

    verts[v].coords[0] = x;
    verts[v].coords[1] = y;
    verts[v].coords[2] = z;
    for (int i = 0; i < verts[v].edgeList.size(); ++i) {
        incident_edge = verts[v].edgeList[i];
        edges[incident_edge].length = dist(verts[edges[incident_edge].v1i].coords, verts[edges[incident_edge].v2i].coords);
    }
    buildHeap();
}

Edge& Mesh::getKthShortestEdge(size_t k) {
    if (k > edges.size())
	    return edges[0];
	size_t kth_index;
	
	for (int i = 0; i <= k; ++i) {
	    kth_index = remove_min();
	}

	buildHeap();
	return edges[kth_index];
}

size_t Mesh::remove_min() {
    size_t root = minHeap[1];

    minHeap[1] = minHeap[minHeap.size() - 1];
    bubble_down(1);
    minHeap.pop_back();
    return root;
}
