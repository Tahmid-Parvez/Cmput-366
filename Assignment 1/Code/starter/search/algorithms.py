import heapq
import math

class State:
    """
    Class to represent a state on grid-based pathfinding problems. The class contains two static variables:
    map_width and map_height containing the width and height of the map. Although these variables are properties
    of the map and not of the state, they are used to compute the hash value of the state, which is used
    in the CLOSED list. 

    Each state has the values of x, y, g, h, and cost. The cost is used as the criterion for sorting the nodes
    in the OPEN list for both Dijkstra's algorithm and A*. For Dijkstra the cost should be the g-value, while
    for A* the cost should be the f-value of the node. 
    """
    map_width = 0
    map_height = 0
    
    def __init__(self, x, y):
        """
        Constructor - requires the values of x and y of the state. All the other variables are
        initialized with the value of 0.
        """
        self._x = x
        self._y = y
        self._g = 0
        self._cost = 0
        self._parent = None
        
    def __repr__(self):
        """
        This method is invoked when we call a print instruction with a state. It will print [x, y],
        where x and y are the coordinates of the state on the map. 
        """
        state_str = "[" + str(self._x) + ", " + str(self._y) + "]"
        return state_str
    
    def __lt__(self, other):
        """
        Less-than operator; used to sort the nodes in the OPEN list
        """
        return self._cost < other._cost
    
    def state_hash(self):
        """
        Given a state (x, y), this method returns the value of x * map_width + y. This is a perfect 
        hash function for the problem (i.e., no two states will have the same hash value). This function
        is used to implement the CLOSED list of the algorithms. 
        """
        return hash((self._x, self._y))
    
    def __eq__(self, other):
        """
        Method that is invoked if we use the operator == for states. It returns True if self and other
        represent the same state; it returns False otherwise. 
        """
        return self._x == other._x and self._y == other._y

    def get_x(self):
        """
        Returns the x coordinate of the state
        """
        return self._x
    
    def set_parent(self, parent):
        """
        Sets the parent of a node in the search tree
        """
        self._parent = parent

    def get_parent(self):
        """
        Returns the parent of a node in the search tree
        """
        return self._parent
    
    def get_y(self):
        """
        Returns the y coordinate of the state
        """
        return self._y
    
    def get_g(self):
        """
        Returns the g-value of the state
        """
        return self._g
        
    def set_g(self, g):
        """
        Sets the g-value of the state
        """
        self._g = g

    def get_cost(self):
        """
        Returns the cost of a state; the cost is determined by the search algorithm
        """
        return self._cost
    
    def set_cost(self, cost):
        """
        Sets the cost of the state; the cost is determined by the search algorithm 
        """
        self._cost = cost

class Dijkstra:

    def __init__(self, start, goal, map):
        self._start = start
        self._goal = goal
        self._map = map
        self._CLOSED = {}

    def RunDijkstra(self):

        OPEN = []
        nodesExpanded = 0

        heapq.heappush(OPEN, self._start)
        self._CLOSED[self._start.state_hash()] = self._start

        while len(OPEN) > 0:
            node = (heapq.heappop(OPEN))
            if node == self._goal:
                path = []
                cost = node.get_g()
                while node is not None:
                    path.append(node)
                    hash_value = node.state_hash()
                    node = self._CLOSED[hash_value].get_parent()
                path = path.reverse()
                return(path, cost ,nodesExpanded)
            children = self._map.successors(node)
            nodesExpanded += 1
            for child in children:
                hash_value = child.state_hash()
                match = False
                for key in self._CLOSED.keys():
                    if hash_value == key:
                        match = True
                if match == False:
                    child.set_parent(node)
                    child.set_cost(child._g)
                    heapq.heappush(OPEN, child)
                    self._CLOSED[hash_value] = child
                else:
                    currentCost = self._CLOSED[hash_value].get_cost()
                    if  currentCost > (child._g):
                        self._CLOSED[hash_value].set_cost(child._g)
                        self._CLOSED[hash_value].set_parent(node)
                        heapq.heappush(OPEN, child)
        
        return(None, -1, nodesExpanded)
    def get_closed_data(self):

        return self._CLOSED
class AStar:

    def __init__(self, start, goal, map):
        self._start = start
        self._goal = goal
        self._map = map
        self._CLOSED = {}

    def RunAStar(self):

        OPEN = []
        nodesExpanded = 0

        heapq.heappush(OPEN, self._start) 
        self._CLOSED[self._start.state_hash()] = self._start

        while len(OPEN) > 0:
            node = (heapq.heappop(OPEN))
            if node == self._goal:
                path = []
                node.set_cost(node._g)
                cost = node.get_cost()
                while node is not None:
                    hash_value = node.state_hash()
                    node = self._CLOSED[hash_value]
                    path.append(node)
                    node = node.get_parent()
                path = path.reverse()
                return(path, cost, nodesExpanded)
            children = self._map.successors(node)
            nodesExpanded += 1
            for child in children:
                hash_value = child.state_hash()
                match = False
                for key in self._CLOSED.keys():
                    if hash_value == key:
                        match = True
                        break
                if match == False:
                    child.set_parent(node)
                    child.set_cost(child._g + self.heuristicCalculation(child))
                    heapq.heappush(OPEN, child)
                    self._CLOSED[hash_value] = child
                else:
                    currentCost = self._CLOSED[hash_value].get_cost()
                    if  currentCost > (child._g + self.heuristicCalculation(child)):
                        self._CLOSED[hash_value].set_g(child._g)
                        self._CLOSED[hash_value].set_cost(child._g + self.heuristicCalculation(child))
                        self._CLOSED[hash_value].set_parent(self._CLOSED[node.state_hash()])
                        child.set_cost(child.get_cost() + self.heuristicCalculation(child))
                        heapq.heappush(OPEN, child)
        
        return(None, -1, nodesExpanded)
    
    def heuristicCalculation(self, node):
        delX = abs(self._goal._x - node._x)
        delY = abs(self._goal._y - node._y)

        h = 1.5*min(delX, delY) + abs(delX - delY)

        return h
    
    def get_closed_data(self):

        return self._CLOSED